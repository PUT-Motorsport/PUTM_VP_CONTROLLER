#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string_view>

namespace putm {

using Wheels = std::array<double, 4>;  // FL, FR, RL, RR

struct TcInput {
  Wheels requested_nm;
  Wheels wheel_rad_s;
  Wheels ground_speed_m_s;
  double vx_m_s;
  double ax_m_s2;
  double max_wheel_torque_nm;
  double dt_s;
  bool enabled;
};

struct TcOutput {
  Wheels torque_nm;
  bool active;
};

struct SlipParams {
  double ratio = 1.08;                     // target wheel speed / ground speed
  double radius = 0.19796667568079587;     // wheel radius [m]
  double min_speed = 1.0;                  // TC inactive below this [m/s]
};

struct PidParams {
  double kp = 500.0;
  double ki = 1500.0;
  double kd = 3.0;
  double derivative_tau = 0.03;            // derivative low-pass [s]
};

struct SmcParams {
  double inertia = 0.45;                   // wheel inertia [kg m^2]
  double wheel_nm_per_unit = 1.078;        // command -> wheel torque
  double observer_tau = 0.04;              // load observer low-pass [s]
  double gain = 10.0;
  double boundary = 2.0;                   // boundary layer / hysteresis [rad/s]
};

struct TcConfig {
  SlipParams slip;
  PidParams pid;
  SmcParams smc;
  double legacy_gain = 80.0;

  void validate() const {
    const auto non_negative = [](double v) { return std::isfinite(v) && v >= 0.0; };
    const auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };

    if (!non_negative(legacy_gain) || !non_negative(pid.kp) || !non_negative(pid.ki) ||
        !non_negative(pid.kd) || !non_negative(smc.gain)) {
      throw std::invalid_argument("Invalid TC parameter");
    }
    if (!(slip.ratio > 1.0) || !positive(slip.ratio) || !positive(slip.radius) ||
        !positive(slip.min_speed) || !positive(pid.derivative_tau) ||
        !positive(smc.inertia) || !positive(smc.wheel_nm_per_unit) ||
        !positive(smc.observer_tau) || !positive(smc.boundary)) {
      throw std::invalid_argument("TC scales/time constants must be positive");
    }
  }
};

class TractionControl {
 public:
  virtual ~TractionControl() = default;
  virtual TcOutput step(const TcInput& input) = 0;
  virtual void reset() = 0;
};

// ---------------------------------------------------------------------------
// Legacy: simple torque cap proportional to excess wheel speed.
// ---------------------------------------------------------------------------
class LegacyTractionControl final : public TractionControl {
 public:
  LegacyTractionControl(double slip_ratio, double gain)
      : slip_ratio_(slip_ratio), gain_(gain) {}

  TcOutput step(const TcInput& in) override {
    TcOutput out{in.requested_nm, false};
    if (!in.enabled) return out;

    constexpr double kWheelRadius = 0.193;
    const double speed_limit = in.vx_m_s * slip_ratio_;

    for (std::size_t i = 0; i < 4; ++i) {
      const double excess = in.wheel_rad_s[i] * kWheelRadius - speed_limit;
      const double limit = excess > 0.0
                               ? std::max(0.0, in.max_wheel_torque_nm - excess * gain_)
                               : in.max_wheel_torque_nm;
      out.torque_nm[i] = std::min(in.requested_nm[i], limit);
      out.active |= out.torque_nm[i] < in.requested_nm[i];
    }
    return out;
  }

  void reset() override {}

 private:
  const double slip_ratio_;
  const double gain_;
};

// ---------------------------------------------------------------------------
// Common base for per-wheel controllers (PID, SMC).
// Handles: input validation, regen pass-through, "active" flag, state reset.
// Derived class implements only limit_wheel() for one wheel.
// ---------------------------------------------------------------------------
template <typename State>
class WheelController : public TractionControl {
 public:
  explicit WheelController(SlipParams slip) : slip_(slip) {}

  TcOutput step(const TcInput& in) final {
    TcOutput out{in.requested_nm, false};
    for (std::size_t i = 0; i < 4; ++i) {
      double limited = 0.0;
      if (is_valid(in, i)) {
        limited = limit_wheel(in, i, states_[i]);  // always run: keeps state fresh
      } else {
        states_[i] = {};
      }
      const double requested = in.requested_nm[i];
      out.torque_nm[i] = requested <= 0.0 ? requested : limited;  // regen untouched
      out.active |= out.torque_nm[i] < requested;
    }
    return out;
  }

  void reset() override { states_ = {}; }

 protected:
  virtual double limit_wheel(const TcInput& in, std::size_t i, State& s) = 0;

  // True when TC should actually intervene on this wheel.
  bool should_control(const TcInput& in, std::size_t i) const {
    return in.enabled && in.requested_nm[i] > 0.0 &&
           in.ground_speed_m_s[i] >= slip_.min_speed;
  }

  static double passthrough(const TcInput& in, std::size_t i) {
    return std::clamp(in.requested_nm[i], -in.max_wheel_torque_nm, in.max_wheel_torque_nm);
  }

  static double demand(const TcInput& in, std::size_t i) {
    return std::clamp(in.requested_nm[i], 0.0, in.max_wheel_torque_nm);
  }

  const SlipParams slip_;
  std::array<State, 4> states_{};

 private:
  static bool is_valid(const TcInput& in, std::size_t i) {
    return std::isfinite(in.requested_nm[i]) && std::isfinite(in.wheel_rad_s[i]) &&
           std::isfinite(in.ground_speed_m_s[i]) && std::isfinite(in.ax_m_s2) &&
           std::isfinite(in.dt_s) && in.dt_s > 0.0 && in.max_wheel_torque_nm > 0.0;
  }
};

// ---------------------------------------------------------------------------
// PID on slip error. Output = how much torque to take away from demand.
// ---------------------------------------------------------------------------
struct PidState {
  double integral = 0.0;
  double derivative = 0.0;
  double error = 0.0;
};

class PidTractionControl final : public WheelController<PidState> {
 public:
  PidTractionControl(SlipParams slip, PidParams p) : WheelController(slip), p_(p) {}

 private:
  double limit_wheel(const TcInput& in, std::size_t i, PidState& s) override {
    if (!should_control(in, i)) {
      s = {};
      return passthrough(in, i);
    }

    const double dt = in.dt_s;
    const double v = in.ground_speed_m_s[i];
    const double max_torque = in.max_wheel_torque_nm;
    const double target = demand(in, i);

    // error > 0  ->  wheel slips more than allowed
    const double slip = (slip_.radius * in.wheel_rad_s[i] - v) / v;
    const double error = slip - (slip_.ratio - 1.0);

    // Low-pass filtered derivative
    s.derivative += dt / (p_.derivative_tau + dt) * ((error - s.error) / dt - s.derivative);
    s.error = error;

    // Integral with anti-windup: don't grow it once reduction saturates demand
    const double pd = p_.kp * error + p_.kd * s.derivative;
    const double new_integral = std::max(0.0, s.integral + p_.ki * error * dt);
    if (error < 0.0 || pd + new_integral <= target) {
      s.integral = std::min(new_integral, max_torque);
    }

    const double reduction = std::clamp(pd + s.integral, 0.0, target);
    return target - reduction;
  }

  const PidParams p_;
};

// ---------------------------------------------------------------------------
// Sliding mode control with wheel-load observer.
// ---------------------------------------------------------------------------
struct SmcState {
  double omega = 0.0;     // last wheel speed
  double load = 0.0;      // estimated road load torque
  double previous = 0.0;  // last applied torque command
  bool ready = false;
  bool active = false;
};

class SmcTractionControl final : public WheelController<SmcState> {
 public:
  SmcTractionControl(SlipParams slip, SmcParams p) : WheelController(slip), p_(p) {}

  void set_previous_applied_torque(unsigned wheel, double torque) {
    if (!std::isfinite(torque)) throw std::invalid_argument("Nonfinite applied torque");
    states_.at(wheel).previous = torque;
  }

 private:
  double limit_wheel(const TcInput& in, std::size_t i, SmcState& s) override {
    const double omega = in.wheel_rad_s[i];
    update_load_observer(s, omega, in.dt_s);

    if (!should_control(in, i)) {
      s.active = false;
      s.previous = passthrough(in, i);
      return s.previous;
    }

    // surface > 0  ->  wheel faster than target speed
    const double target_omega = slip_.ratio * in.ground_speed_m_s[i] / slip_.radius;
    const double surface = omega - target_omega;

    // Hysteresis: enter on any overspeed, leave when clearly below target
    if (surface > 0.0) s.active = true;
    else if (surface < -p_.boundary) s.active = false;

    double torque = demand(in, i);
    if (s.active) {
      const double feedforward = s.load + p_.inertia * slip_.ratio * in.ax_m_s2 / slip_.radius;
      const double correction = p_.gain * surface / (std::abs(surface) + p_.boundary);
      torque = std::clamp((feedforward - correction) / p_.wheel_nm_per_unit, 0.0, torque);
    }

    s.previous = torque;
    return torque;
  }

  // load = applied torque - inertia * angular acceleration, low-pass filtered
  void update_load_observer(SmcState& s, double omega, double dt) const {
    if (!s.ready) {
      s.omega = omega;
      s.ready = true;
    }
    const double measured = s.previous * p_.wheel_nm_per_unit -
                            p_.inertia * (omega - s.omega) / dt;
    s.load += dt / (p_.observer_tau + dt) * (measured - s.load);
    s.omega = omega;
  }

  const SmcParams p_;
};

// ---------------------------------------------------------------------------
inline std::unique_ptr<TractionControl> make_traction_control(std::string_view algorithm,
                                                              const TcConfig& config) {
  config.validate();
  if (algorithm == "legacy")
    return std::make_unique<LegacyTractionControl>(config.slip.ratio, config.legacy_gain);
  if (algorithm == "pid") return std::make_unique<PidTractionControl>(config.slip, config.pid);
  if (algorithm == "smc") return std::make_unique<SmcTractionControl>(config.slip, config.smc);
  throw std::invalid_argument("tc_algorithm must be legacy, pid or smc");
}

}  // namespace putm