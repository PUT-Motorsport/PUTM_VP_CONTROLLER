#pragma once

#include <Eigen/Dense>

namespace putm {

class VelocityEkf {
 public:
  VelocityEkf() { reset(); }

  void reset();

  // vy przed tanh(vy/2) z wyjścia step(); odometria DV całkuje pozycję, więc potrzebuje pełnej wartości.
  double vy_state() const { return x_(1); }

  void step(double ax, double ay, double r,
            double w_fl, double w_fr, double w_rl, double w_rr,
            double delta_l, double delta_r, double dt,
            double &vx_est, double &vy_est);

 private:
  Eigen::Vector2d x_;
  Eigen::Matrix2d P_;
};

}
