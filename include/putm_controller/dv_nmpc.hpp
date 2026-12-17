#pragma once
#include <array>

#include "putm_controller/dv_core.hpp"

struct dv_nmpc_solver_capsule;

namespace putm::dv {

struct State { double X, Y, yaw, vx, vy, r, delta; };

struct Command {
  double delta = 0;                        // zadany średni kąt kół [rad]
  std::array<double, 4> tau{0, 0, 0, 0};   // fl fr rl rr [Nm na koło]
  int status = 0;
};

// Solver dv_nmpc (C z acados) z tą samą obsługą warm startu co DV_NMPC.m.
class Nmpc {
 public:
  Nmpc();
  ~Nmpc();
  Nmpc(const Nmpc &) = delete;
  Nmpc &operator=(const Nmpc &) = delete;

  void reset();
  void set_max_torque(double nm);  // Nm na koło, najwyżej TAU_MAX; wywołać po konstrukcji (solver ma wbudowane 100)
  Command step(const State &x, const std::array<double, 4> &fz, const Window &ref);

 private:
  dv_nmpc_solver_capsule *capsule_;
  bool need_seed_ = true, have_cmd_ = false;
  Command last_;
  std::array<double, 4> prev_tau_{0, 0, 0, 0};
  double max_torque_ = TAU_MAX;
};

}  // namespace putm::dv
