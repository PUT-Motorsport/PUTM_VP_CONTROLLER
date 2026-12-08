#include "putm_controller/velocity_ekf.hpp"

#include <algorithm>
#include <cmath>

namespace putm {

void VelocityEkf::reset() {
  x_ << 0.0, 0.0;
  P_ = Eigen::Matrix2d::Identity() * 0.1;
}

void VelocityEkf::step(double ax, double ay, double r,
                       double w_fl, double w_fr, double w_rl, double w_rr,
                       double delta_l, double delta_r, double dt,
                       double &vx_est, double &vy_est) {

    const double c   = 0.621;
    const double b   = 0.765;

    const double ekf_radius = 0.19796667568079587;
    const double q_vx      = 1.0758990651822484e-05;
    const double q_vy      = 0.00010;
    const double r_wheels  = 0.00011281886561156897;
    const double r_yaw     = 0.007262;
    const double r_zlvu    = 0.00969129;
    const double ax_pen    = 5.489146114192582e-05;

    Eigen::Matrix2d Q;
    Q << q_vx, 0.0,
         0.0,  q_vy;

    double delta = (delta_l + delta_r) / 2.0;
    double ax_safe = std::clamp(ax, -18.0, 18.0);
    double ay_safe = std::clamp(ay, -20.0, 20.0);

    // PREDYKCJA
    Eigen::Vector2d x_pred;
    x_pred(0) = x_(0) + (ax_safe + x_(1) * r) * dt;
    x_pred(1) = x_(1) + (ay_safe - x_(0) * r) * dt;

    Eigen::Matrix2d F;
    F << 1.0,      r * dt,
        -r * dt,   1.0;

    Eigen::Matrix2d P_pred = F * P_ * F.transpose() + Q;

    // POMIARY KÓŁ
    Eigen::Vector4d z_wheels, z_pred_wheels;
    z_wheels(0) = w_fl * ekf_radius * std::cos(delta_l);
    z_wheels(1) = w_fr * ekf_radius * std::cos(delta_r);
    z_wheels(2) = w_rl * ekf_radius;
    z_wheels(3) = w_rr * ekf_radius;

    z_pred_wheels(0) = x_pred(0) - r * c;
    z_pred_wheels(1) = x_pred(0) + r * c;
    z_pred_wheels(2) = x_pred(0) - r * c;
    z_pred_wheels(3) = x_pred(0) + r * c;

    Eigen::Vector4d y_wheels = z_wheels - z_pred_wheels;

    // DETEKCJA TRYBU
    double avg_wheel_speed = z_wheels.cwiseAbs().mean();
    bool is_stopped  = (avg_wheel_speed < 0.1) && (x_pred(0) < 0.3);
    bool is_straight = (std::abs(delta) < 0.03) && (std::abs(r) < 0.05);

    Eigen::Matrix<double, 5, 1> z_full, z_pred_full;
    z_full.head<4>()      = z_wheels;
    z_pred_full.head<4>() = z_pred_wheels;
    z_pred_full(4)        = x_pred(1);

    Eigen::Matrix<double, 5, 2> H = Eigen::Matrix<double, 5, 2>::Zero();
    H.col(0) << 1, 1, 1, 1, 0;
    H.col(1) << 0, 0, 0, 0, 1;

    Eigen::Matrix<double, 5, 5> R_adaptive = Eigen::Matrix<double, 5, 5>::Zero();

    if (is_stopped) {
        z_full(4)   = 0.0;
        R_adaptive  = Eigen::Matrix<double, 5, 5>::Identity() * 1e-4;
    } else {
        int wheels_slipping = 0;

        for (int i = 0; i < 4; i++) {
            double slip = 0.0;
            if (x_pred(0) > 1.0) {
                slip = std::abs(y_wheels(i)) / x_pred(0);
            }

            if (slip > 0.4) {
                wheels_slipping++;
                R_adaptive(i, i) = 5.0;
            } else {
                R_adaptive(i, i) = r_wheels + std::abs(ax_safe) * ax_pen;
            }
        }

        if (wheels_slipping >= 3) {
            for (int i = 0; i < 4; i++) {
                R_adaptive(i, i) = 1.0;
            }
        }

        // Pomiar boczny
        if (is_straight) {
            z_full(4)    = 0.0;
            R_adaptive(4, 4) = r_zlvu;
        } else {
            z_full(4)    = r * b;
            R_adaptive(4, 4) = r_yaw + std::abs(ay_safe) * 0.2;
        }
    }

    // KOREKCJA
    Eigen::Matrix<double, 5, 1> y = z_full - z_pred_full;
    Eigen::Matrix<double, 5, 5> S = H * P_pred * H.transpose() + R_adaptive;
    Eigen::Matrix<double, 2, 5> K = P_pred * H.transpose() * S.inverse();

    x_ = x_pred + K * y;
    P_ = (Eigen::Matrix2d::Identity() - K * H) * P_pred;

    // ZABEZPIECZENIA
    if (x_(0) < 0.0) x_(0) = 0.0;

    vx_est = x_(0);
    vy_est = std::tanh(x_(1) / 2.0);
}

}
