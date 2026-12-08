#pragma once

#include <algorithm>
#include <cmath>

namespace putm::nmpc_grip {

constexpr double A = 0.765, B = 0.765, C_HW = 0.62;
constexpr double RE = 0.198;
constexpr double EV = 0.5;
constexpr double FZ_MIN = 50.0, FZ0 = 800.0, LAM_MU = 1.4 / 2.424951564;
constexpr double RHO_GRIP = 0.95;
constexpr double POS_X[4] = { A,  A, -B, -B};
constexpr double POS_Y[4] = { C_HW, -C_HW, C_HW, -C_HW};

inline double slip_angle(double vx, double vy, double r, double delta, int i) {
  const double Vx = vx - r * POS_Y[i];
  const double Vy = vy + r * POS_X[i];
  const double Vl =  Vx * std::cos(delta) + Vy * std::sin(delta);
  const double Vc = -Vx * std::sin(delta) + Vy * std::cos(delta);
  return std::atan2(Vc, std::sqrt(Vl * Vl + EV * EV));
}

inline double fx_max(double alpha, double Fz) {
  Fz = std::max(Fz, FZ_MIN);
  const double dfz = (Fz - FZ0) / FZ0;
  const double mux = LAM_MU * (2.749 - 0.201 * dfz);                 // PDX1, PDX2
  const double Bxa = 13.91 * std::cos(std::atan(14.85 * 0.15));      // RBX1, RBX2
  const double Exa = -0.7759 + 0.5009 * dfz;                         // REX1, REX2
  const double Gxa = std::cos(0.7595 * std::atan(
      Bxa * alpha - Exa * (Bxa * alpha - std::atan(Bxa * alpha))));  // RCX1
  return mux * Fz * Gxa;
}

inline double clip_t_ref(double t_ref_raw, double vx, double vy, double r,
                         const double delta[4], const double Fz[4]) {
  double t_cap = 0.0;
  for (int i = 0; i < 4; i++) {
    t_cap += RHO_GRIP * RE * fx_max(slip_angle(vx, vy, r, delta[i], i), Fz[i]);
  }
  return std::clamp(t_ref_raw, -t_cap, t_cap);
}

}
