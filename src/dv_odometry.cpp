// Odometria na testy DV: vx, vy z istniejącego EKF (koła + IMU VectorNav), kurs z żyroskopu, X, Y przez całkowanie.
// Tryb no_vectornav: kurs z kąta kierownicy i prędkości kół (r = v*tan(delta)/L), ax z pochodnej prędkości, ay = v*r.
// Dokładny tylko bez poślizgu i podsterowności: spokojna jazda i małe momenty.
// Wyjście: dv/odometry (pozycja od startu węzła; kontroler zeruje ją przy przejęciu) i dv/accel (filtrowane ax, ay).
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "putm_controller/dv_core.hpp"
#include "putm_controller/velocity_ekf.hpp"
#include "putm_vcl_interfaces/msg/amk_actual_values1.hpp"
#include "putm_vcl_interfaces/msg/steering_wheel.hpp"

using geometry_msgs::msg::Vector3Stamped;
using putm_vcl_interfaces::msg::AmkActualValues1;
using putm_vcl_interfaces::msg::SteeringWheel;
using namespace std::chrono_literals;

// Ten sam filtr Butterwortha co w controller.cpp (dobrany dla 100 Hz; VectorNav w nagraniach ma 133 Hz).
struct Butterworth {
  double x1 = 0, x2 = 0, y1 = 0, y2 = 0;
  double step(double x) {
    const double y = 0.00988418 * x + 0.01976837 * x1 + 0.00988418 * x2 + 1.69972730 * y1 - 0.73926403 * y2;
    x2 = x1; x1 = x; y2 = y1; y1 = y;
    return y;
  }
};

class DvOdometry : public rclcpp::Node {
 public:
  DvOdometry() : Node("dv_odometry") {
    steer_sign_ = declare_parameter<double>("steer_sensor_sign", 1.0);
    no_vn_ = declare_parameter<bool>("no_vectornav", false);
    wheelbase_ = declare_parameter<double>("wheelbase", 1.525);        // m, pomiar z bolidu
    steer_zero_ = declare_parameter<int>("steer_zero", 0);             // odczyt czujnika przy kołach na wprost
    steer_gain_ = declare_parameter<double>("steer_gain", 1.0);        // kalibracja skrętem o znanym kącie
    if (!(wheelbase_ > 1.0 && steer_gain_ > 0.5 && steer_gain_ < 1.5)) throw std::runtime_error("Zła kalibracja odometrii");
    if (no_vn_)
      map_.load(ament_index_cpp::get_package_share_directory("putm_controller") + "/config/dv_steering_table.csv");
    odometry_ = create_publisher<nav_msgs::msg::Odometry>("dv/odometry", 1);
    accel_ = create_publisher<Vector3Stamped>("dv/accel", 1);
    // Osie /vectornav/imu na bolidzie (vn_sensor_msgs, use_enu: true): x do tyłu, y w prawo, z w górę.
    // Wyznaczone z nagrań testów względem prędkości kół; po przełożeniu czujnika albo zmianie use_enu sprawdzić.
    if (!no_vn_) subs_.push_back(create_subscription<sensor_msgs::msg::Imu>("vectornav/imu", 1, [this](const sensor_msgs::msg::Imu &m) {
      ax_ = ax_filter_.step(-m.linear_acceleration.x);
      ay_ = ay_filter_.step(-m.linear_acceleration.y);
      r_raw_ = m.angular_velocity.z;
      r_ = r_filter_.step(r_raw_);
      imu_stamp_ = now();
    }));
    const char *names[4] = {"front/left", "front/right", "rear/left", "rear/right"};
    for (int i = 0; i < 4; ++i)
      subs_.push_back(create_subscription<AmkActualValues1>(
          std::string("putm_vcl/amk/") + names[i] + "/actual_values1", 1, [this, i](const AmkActualValues1 &m) {
            rpm_[i] = std::abs(m.actual_velocity);
            wheel_stamp_[i] = now();
          }));
    subs_.push_back(create_subscription<SteeringWheel>("putm_vcl/steering_wheel", 1, [this](const SteeringWheel &m) {
      steer_count_ = m.steering_wheel_position;
      steer_stamp_ = now();
    }));
    timer_ = create_wall_timer(10ms, [this]() { step(); });
  }

 private:
  void step() {
    const auto t = now();
    auto fresh = [&t](const rclcpp::Time &stamp) { return stamp.nanoseconds() > 0 && (t - stamp).seconds() < 0.1; };
    bool ok = no_vn_ ? fresh(steer_stamp_) : fresh(imu_stamp_);
    for (const auto &stamp : wheel_stamp_) ok = ok && fresh(stamp);
    if (!ok) {
      last_.reset();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Brak świeżych danych %s", no_vn_ ? "kół lub czujnika kierownicy" : "IMU lub kół");
      return;
    }
    const double dt = last_ ? std::clamp((t - *last_).seconds(), 0.0, 0.05) : 0.01;
    last_ = t;

    double w[4];
    bool stopped = true;
    for (int i = 0; i < 4; ++i) {
      w[i] = rpm_[i] * (M_PI / 30.0) / 11.0;
      stopped = stopped && rpm_[i] < 20.0;  // ok. 0.04 m/s
    }
    double delta = steer_sign_ * 0.16 * steer_count_ * M_PI / 180.0;  // jak convert_steering_angle
    if (no_vn_) {  // tu kurs zależy od skrętu, więc zmierzona mapa (ta sama co w kontrolerze) i kalibracja zera
      const double stw = steer_sign_ * (steer_count_ - steer_zero_) * (90.0 / 135.0) * M_PI / 180.0;
      delta = steer_gain_ * map_.wheel(stw);
      from_wheels(w, stopped, delta, dt);
    }
    double vx = 0, vy = 0;
    ekf_.step(ax_, ay_, r_, w[0], w[1], w[2], w[3], delta, delta, dt, vx, vy);
    vy = ekf_.vy_state();

    // bias żyroskopu uśredniany na postoju; to on najmocniej wpływa na dryf kursu
    if (!no_vn_ && stopped && std::abs(r_raw_ - bias_) < 0.05) bias_ += dt / (dt + 3.0) * (r_raw_ - bias_);
    const double r = r_ - bias_;
    if (!stopped) {
      yaw_ += (r_raw_ - bias_) * dt;
      X_ += (vx * std::cos(yaw_) - vy * std::sin(yaw_)) * dt;
      Y_ += (vx * std::sin(yaw_) + vy * std::cos(yaw_)) * dt;
    }

    nav_msgs::msg::Odometry msg;
    msg.header.stamp = t;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = X_;
    msg.pose.pose.position.y = Y_;
    msg.pose.pose.orientation.z = std::sin(yaw_ / 2);
    msg.pose.pose.orientation.w = std::cos(yaw_ / 2);
    msg.twist.twist.linear.x = stopped ? 0.0 : vx;
    msg.twist.twist.linear.y = stopped ? 0.0 : vy;
    msg.twist.twist.angular.z = r;
    odometry_->publish(msg);
    Vector3Stamped accel;
    accel.header.stamp = t;
    accel.vector.x = ax_;
    accel.vector.y = ay_;
    accel_->publish(accel);
  }

  // Zastępuje IMU: te same zmienne, które normalnie ustawia callback VectorNava.
  void from_wheels(const double *w, bool stopped, double delta, double dt) {
    constexpr double RADIUS = 0.19796667568079587;  // jak w EKF
    const double speed = (w[0] + w[1] + w[2] + w[3]) / 4 * RADIUS;
    r_raw_ = stopped ? 0.0 : speed * std::tan(delta) / wheelbase_;
    r_ = r_filter_.step(r_raw_);
    const double accel = prev_speed_ ? (speed - *prev_speed_) / std::max(dt, 0.005) : 0.0;
    prev_speed_ = speed;
    ax_ = ax_filter_.step(accel);
    ay_ = ay_filter_.step(speed * r_raw_);
  }

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr accel_;
  rclcpp::TimerBase::SharedPtr timer_;
  putm::VelocityEkf ekf_;
  Butterworth ax_filter_, ay_filter_, r_filter_;
  rclcpp::Time imu_stamp_{0, 0, RCL_ROS_TIME};
  std::array<rclcpp::Time, 4> wheel_stamp_{rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Time(0, 0, RCL_ROS_TIME),
                                          rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Time(0, 0, RCL_ROS_TIME)};
  std::optional<rclcpp::Time> last_;
  double ax_ = 0, ay_ = 0, r_ = 0, r_raw_ = 0, bias_ = 0, yaw_ = 0, X_ = 0, Y_ = 0, steer_sign_ = 1;
  double rpm_[4] = {0, 0, 0, 0};
  int steer_count_ = 0;
  bool no_vn_ = false;
  int steer_zero_ = 0;
  double wheelbase_ = 1.525, steer_gain_ = 1.0;
  putm::dv::SteerMap map_;
  rclcpp::Time steer_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<double> prev_speed_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DvOdometry>());
  rclcpp::shutdown();
}
