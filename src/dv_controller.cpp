// Kontroler DV: pedał > 0.5 przejmuje, puszczenie (< 0.3) oddaje. Jedyny warunek przerwania to pedał
// (brak wiadomości o pedale liczy się jak puszczony). NMPC 10 Hz, momenty publikowane 100 Hz.
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "putm_controller/dv_nmpc.hpp"
#include "putm_vcl_interfaces/msg/frontbox_driver_input.hpp"
#include "putm_vcl_interfaces/msg/odrive_command.hpp"
#include "putm_vcl_interfaces/msg/odrive_feedback.hpp"
#include "putm_vcl_interfaces/msg/setpoints.hpp"
#include "putm_vcl_interfaces/msg/steering_wheel.hpp"

using geometry_msgs::msg::Vector3Stamped;
using std_msgs::msg::Float64MultiArray;
using namespace putm_vcl_interfaces::msg;
using namespace std::chrono_literals;
namespace dv = putm::dv;

constexpr double NOMINAL_TORQUE = 9.8, DRIVE_RATIO = 11.0;

class DvController : public rclcpp::Node {
  enum class Mode { IDLE, ARMED, ACTIVE, FINISHED };

 public:
  DvController() : Node("dv_controller") {
    engage_ = declare_parameter<double>("engage_threshold", 0.5);
    release_ = declare_parameter<double>("release_threshold", 0.3);
    steering_ = declare_parameter<bool>("enable_steering", false);
    gear_ = declare_parameter<double>("odrive_gear_ratio", 0.0);  // obroty silnika na obrót kierownicy
    odrive_sign_ = declare_parameter<double>("odrive_sign", 1.0);
    sensor_sign_ = declare_parameter<double>("steer_sensor_sign", 1.0);
    if (!(release_ > 0 && release_ < engage_ && engage_ < 1)) throw std::runtime_error("Złe progi pedału");
    const double max_torque = declare_parameter<double>("max_torque", dv::TAU_MAX);  // Nm na koło
    if (!(max_torque > 0 && max_torque <= dv::TAU_MAX + 1e-6)) throw std::runtime_error("max_torque poza (0, 107.8] Nm");
    nmpc_.set_max_torque(max_torque);
    map_.load(ament_index_cpp::get_package_share_directory("putm_controller") + "/config/dv_steering_table.csv");

    setpoints_ = create_publisher<Setpoints>("putm_vcl/setpoints", 1);
    odrive_ = create_publisher<OdriveCommand>("putm_vcl/odrive_out", 1);
    state_ = create_publisher<std_msgs::msg::String>("dv/state", 1);
    debug_ = create_publisher<Float64MultiArray>("dv/debug", 10);
    subs_.push_back(create_subscription<Float64MultiArray>(
        "dv/trajectory", rclcpp::QoS(1).reliable().transient_local(), [this](const Float64MultiArray &m) {
          if (mode_ == Mode::ACTIVE) return;
          path_ = dv::Path::unpack(m.data);
          if (!path_.valid()) RCLCPP_ERROR(get_logger(), "Zła trajektoria");
        }));
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>("dv/odometry", 1, [this](const nav_msgs::msg::Odometry &m) {
      const double yaw = 2 * std::atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w);
      yaw_ += dv::wrap(yaw - yaw_);  // kurs bez skoków o 2*pi
      X_ = m.pose.pose.position.x;
      Y_ = m.pose.pose.position.y;
      vx_ = m.twist.twist.linear.x;
      vy_ = m.twist.twist.linear.y;
      r_ = m.twist.twist.angular.z;
      odom_stamp_ = now();
    }));
    subs_.push_back(create_subscription<Vector3Stamped>("dv/accel", 1, [this](const Vector3Stamped &m) {
      ax_ = m.vector.x;
      ay_ = m.vector.y;
    }));
    subs_.push_back(create_subscription<FrontboxDriverInput>(
        "putm_vcl/frontbox_driver_input", 1, [this](const FrontboxDriverInput &m) {
          pedal_ = m.pedal_position / 450.0;
          pedal_stamp_ = now();
        }));
    subs_.push_back(create_subscription<SteeringWheel>("putm_vcl/steering_wheel", 1, [this](const SteeringWheel &m) {
      stw_ = sensor_sign_ * m.steering_wheel_position * (90.0 / 135.0) * M_PI / 180.0;
      stw_stamp_ = now();
    }));
    subs_.push_back(create_subscription<OdriveFeedback>("putm_vcl/odrive_in", 1, [this](const OdriveFeedback &m) {
      odrive_pos_ = m.pos_estimate;
      odrive_stamp_ = now();
    }));
    timer_ = create_wall_timer(10ms, [this]() { step(); });
    if (!steering_) RCLCPP_WARN(get_logger(), "Skręt wyłączony: można przejąć tylko na trajektorii prostej");
  }

 private:
  bool fresh(const rclcpp::Time &stamp, double timeout = 0.2) {
    return stamp.nanoseconds() > 0 && (now() - stamp).seconds() < timeout;
  }

  // nullptr, gdy można uzbroić
  const char *not_ready() {
    if (!path_.valid()) return "brak trajektorii";
    if (!fresh(odom_stamp_)) return "brak odometrii";
    if (!fresh(pedal_stamp_)) return "brak sygnału pedału";
    if (std::abs(vx_) > 0.3) return "bolid się porusza";
    if (!steering_) return path_.straight() ? nullptr : "skręt wyłączony, a trajektoria nie jest prosta";
    if (!(gear_ > 0)) return "nie ustawione przełożenie ODrive";
    if (!fresh(stw_stamp_)) return "brak czujnika kierownicy";
    if (!fresh(odrive_stamp_)) return "brak odpowiedzi ODrive";
    return nullptr;
  }

  void change(Mode mode, const char *why) {
    static const char *names[] = {"IDLE", "ARMED", "ACTIVE", "FINISHED"};
    RCLCPP_INFO(get_logger(), "%s -> %s (%s)", names[static_cast<int>(mode_)], names[static_cast<int>(mode)], why);
    if (mode_ == Mode::ACTIVE && steering_) release_ticks_ = 50;  // przez 0.5 s wysyłaj ODrive IDLE
    mode_ = mode;
    cmd_ = dv::Command{};
    std_msgs::msg::String msg;
    msg.data = names[static_cast<int>(mode)];
    state_->publish(msg);
  }

  void engage() {
    nmpc_.reset();
    reference_.reset();
    X0_ = X_;
    Y0_ = Y_;
    yaw0_ = yaw_;
    stw0_ = stw_;
    odrive0_ = odrive_pos_;
    tick_ = 0;
    release_ticks_ = 0;
    change(Mode::ACTIVE, "pedał wciśnięty");
  }

  void step() {
    const bool released = !fresh(pedal_stamp_) || pedal_ < release_;
    switch (mode_) {
      case Mode::IDLE:
        if (released) {
          const char *why = not_ready();
          if (!why) change(Mode::ARMED, "gotowy, pedał puszczony");
          else RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "Nie uzbrajam: %s", why);
        }
        break;
      case Mode::ARMED:
        if (const char *why = not_ready()) change(Mode::IDLE, why);
        else if (pedal_ > engage_) engage();
        break;
      case Mode::ACTIVE:
        if (released) change(Mode::IDLE, "pedał puszczony");
        break;
      case Mode::FINISHED:
        if (released) change(Mode::IDLE, "pedał puszczony");
        break;
    }

    if (mode_ == Mode::ACTIVE) {
      if (!fresh(odom_stamp_, 0.1)) {
        cmd_.tau = {0, 0, 0, 0};  // bez odometrii nie ma czego liczyć; tryb zostaje
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 500, "Brak odometrii, momenty 0");
      } else if (tick_++ % 10 == 0) {
        solve();
      }
    }
    publish();
  }

  void solve() {
    const auto start = std::chrono::steady_clock::now();
    // pozycja względem miejsca i kursu z chwili przejęcia
    const double c = std::cos(yaw0_), s = std::sin(yaw0_);
    const double X = c * (X_ - X0_) + s * (Y_ - Y0_), Y = -s * (X_ - X0_) + c * (Y_ - Y0_), yaw = yaw_ - yaw0_;
    const auto window = reference_.window(path_, X, Y, yaw, vx_);
    // margines 1.5 m (w symulacji DV_Hold ma 0.5): przy zaniżonej odometrii bolid stawał przed metą i ruszał od nowa
    if (reference_.s0 > path_.path_len - 1.5 && vx_ < 0.5) {
      change(Mode::FINISHED, "koniec trajektorii");
      return;
    }

    // load transfer jak w controller.cpp, masa jak w modelu solvera
    const double m = 280.0, g = 9.81, a = 0.765, b = 0.765, half = 0.621, L = a + b, h = 0.3;
    const double fzf = m * g * b / (2 * L), fzr = m * g * a / (2 * L), dx = m * h * ax_ / (2 * L);
    const double dyf = m * h * ay_ * b / (2 * L * half), dyr = m * h * ay_ * a / (2 * L * half);
    std::array<double, 4> fz{fzf - dx - dyf, fzf - dx + dyf, fzr + dx - dyr, fzr + dx + dyr};
    for (double &value : fz) value = std::max(value, 10.0);

    const double delta = fresh(stw_stamp_) ? map_.wheel(stw_) : 0.0;
    cmd_ = nmpc_.step({X, Y, yaw, vx_, vy_, r_, delta}, fz, window);
    if (vx_ < 0.5)  // prędkości kół nie mają znaku: ujemny moment przy postoju cofałby bolid
      for (double &tau : cmd_.tau) tau = std::max(tau, 0.0);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    if (cmd_.status != 0) RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 500, "dv_nmpc status %d", cmd_.status);

    Float64MultiArray debug;  // vx vy r X Y yaw s0 e_n delta delta_cmd tau_fl fr rl rr status czas_ms
    debug.data = {vx_, vy_, r_, X, Y, yaw, reference_.s0, reference_.e_n, delta, cmd_.delta,
                  cmd_.tau[0], cmd_.tau[1], cmd_.tau[2], cmd_.tau[3], static_cast<double>(cmd_.status), ms};
    debug_->publish(debug);
  }

  void publish() {
    auto torque = [this](int i) {  // Nm na koło -> promile momentu nominalnego silnika
      return static_cast<int32_t>(std::lround(cmd_.tau[i] / DRIVE_RATIO / NOMINAL_TORQUE * 1000.0));  // bez ucięcia 107.8 -> 999
    };
    Setpoints msg;
    msg.front_left.torque = torque(0);
    msg.front_right.torque = torque(1);
    msg.rear_left.torque = torque(2);
    msg.rear_right.torque = torque(3);
    setpoints_->publish(msg);

    if (!steering_) return;
    OdriveCommand out;
    if (mode_ == Mode::ACTIVE && tick_ > 0) {
      // względem pozycji z chwili przejęcia, więc zero enkodera ODrive nie ma znaczenia
      const double turns = (map_.stw(cmd_.delta) - stw0_) / (2 * M_PI);
      out.axis_state = OdriveCommand::AXIS_STATE_CLOSED_LOOP_CONTROL;
      out.control_mode = OdriveCommand::CONTROL_MODE_POSITION;
      out.input_mode = OdriveCommand::INPUT_MODE_TRAP_TRAJ;
      out.input_pos = static_cast<float>(odrive0_ + odrive_sign_ * gear_ * turns);
    } else if (release_ticks_ > 0) {
      --release_ticks_;
      out.axis_state = OdriveCommand::AXIS_STATE_IDLE;
      out.input_pos = static_cast<float>(odrive_pos_);
    } else {
      return;
    }
    odrive_->publish(out);
  }

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Publisher<Setpoints>::SharedPtr setpoints_;
  rclcpp::Publisher<OdriveCommand>::SharedPtr odrive_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_;
  rclcpp::Publisher<Float64MultiArray>::SharedPtr debug_;
  rclcpp::TimerBase::SharedPtr timer_;

  dv::Nmpc nmpc_;
  dv::Reference reference_;
  dv::Path path_;
  dv::SteerMap map_;
  dv::Command cmd_;
  Mode mode_ = Mode::IDLE;
  int tick_ = 0, release_ticks_ = 0;
  bool steering_ = false;
  double engage_, release_, gear_, odrive_sign_, sensor_sign_;
  double pedal_ = 0, X_ = 0, Y_ = 0, yaw_ = 0, vx_ = 0, vy_ = 0, r_ = 0, ax_ = 0, ay_ = 0;
  double X0_ = 0, Y0_ = 0, yaw0_ = 0, stw_ = 0, stw0_ = 0, odrive_pos_ = 0, odrive0_ = 0;
  rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME}, pedal_stamp_{0, 0, RCL_ROS_TIME}, stw_stamp_{0, 0, RCL_ROS_TIME},
      odrive_stamp_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DvController>());
  rclcpp::shutdown();
}
