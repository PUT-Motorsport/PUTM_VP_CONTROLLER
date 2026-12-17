#include "putm_controller/dv_nmpc.hpp"

extern "C" {
#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_dv_nmpc.h"
}

namespace putm::dv {

namespace {
constexpr int N = DV_NMPC_N, NX = DV_NMPC_NX, NU = DV_NMPC_NU, NP = DV_NMPC_NP;
static_assert(N + 1 == NODES && NX == 11 && NU == 5 && NP == 10, "solver nie pasuje do dv_core");
}  // namespace

Nmpc::Nmpc() : capsule_(dv_nmpc_acados_create_capsule()) {
  if (dv_nmpc_acados_create(capsule_) != 0) throw std::runtime_error("Nie udało się utworzyć solvera dv_nmpc");
  set_max_torque(TAU_MAX);
}

Nmpc::~Nmpc() {
  dv_nmpc_acados_free(capsule_);
  dv_nmpc_acados_free_capsule(capsule_);
}

void Nmpc::set_max_torque(double nm) {
  max_torque_ = std::clamp(nm, 0.0, TAU_MAX);
  // miękkie ograniczenia stanów [delta, tau x4] w węzłach 1..N-1; delta zostaje z wygenerowanego solvera
  auto *config = dv_nmpc_acados_get_nlp_config(capsule_);
  auto *dims = dv_nmpc_acados_get_nlp_dims(capsule_);
  auto *in = dv_nmpc_acados_get_nlp_in(capsule_);
  auto *out = dv_nmpc_acados_get_nlp_out(capsule_);
  const double brake = -brake_torque(max_torque_);
  for (int k = 1; k < N; ++k) {
    double lb[DV_NMPC_NBX], ub[DV_NMPC_NBX];
    ocp_nlp_constraints_model_get(config, dims, in, k, "lbx", lb);
    ocp_nlp_constraints_model_get(config, dims, in, k, "ubx", ub);
    for (int i = 1; i < DV_NMPC_NBX; ++i) { lb[i] = brake; ub[i] = max_torque_; }
    ocp_nlp_constraints_model_set(config, dims, in, out, k, "lbx", lb);
    ocp_nlp_constraints_model_set(config, dims, in, out, k, "ubx", ub);
  }
}

void Nmpc::reset() {
  dv_nmpc_acados_reset(capsule_, 1);
  need_seed_ = true;
  have_cmd_ = false;
  prev_tau_ = {0, 0, 0, 0};
}

Command Nmpc::step(const State &x, const std::array<double, 4> &fz, const Window &ref) {
  auto *config = dv_nmpc_acados_get_nlp_config(capsule_);
  auto *dims = dv_nmpc_acados_get_nlp_dims(capsule_);
  auto *in = dv_nmpc_acados_get_nlp_in(capsule_);
  auto *out = dv_nmpc_acados_get_nlp_out(capsule_);
  auto set = [&](int k, const char *field, double *value) { ocp_nlp_out_set(config, dims, out, in, k, field, value); };
  auto get = [&](int k, const char *field, double *value) { ocp_nlp_out_get(config, dims, out, k, field, value); };

  // X, Y względem bieżącej pozycji bolidu
  const auto v = limit_vref(ref, max_torque_);
  double p[NODES][NP];
  for (int k = 0; k <= N; ++k) {
    const double row[NP] = {ref[k].x - x.X, ref[k].y - x.Y, ref[k].yaw, v[k], ref[k].wl, ref[k].wr,
                            fz[0], fz[1], fz[2], fz[3]};
    std::copy_n(row, NP, p[k]);
  }
  const double vx0 = std::max(x.vx, 0.1);
  double x0[NX] = {0, 0, x.yaw, vx0, x.vy, x.r, x.delta, prev_tau_[0], prev_tau_[1], prev_tau_[2], prev_tau_[3]};

  auto seed = [&]() {
    double u0[NU] = {0, 0, 0, 0, 0};
    for (int k = 0; k <= N; ++k) {
      double xk[NX] = {p[k][0], p[k][1], p[k][2], std::max(p[k][3], 0.1), 0, 0, x.delta,
                       prev_tau_[0], prev_tau_[1], prev_tau_[2], prev_tau_[3]};
      set(k, "x", xk);
    }
    for (int k = 0; k < N; ++k) set(k, "u", u0);
  };

  int iterations = vx0 < 1.5 ? 2 : 1;  // przy ruszaniu model jest bardzo nieliniowy
  if (need_seed_) {
    iterations = 6;
    seed();
    need_seed_ = false;
  }

  ocp_nlp_constraints_model_set(config, dims, in, out, 0, "lbx", x0);
  ocp_nlp_constraints_model_set(config, dims, in, out, 0, "ubx", x0);
  for (int k = 0; k <= N; ++k) dv_nmpc_acados_update_params(capsule_, k, p[k], NP);

  Command cmd;
  for (int i = 0; i < iterations; ++i) {
    cmd.status = dv_nmpc_acados_solve(capsule_);
    if (cmd.status != 0) break;
  }

  if (cmd.status == 0) {
    double x1[NX];
    get(1, "x", x1);
    cmd.delta = x1[6];
    for (int i = 0; i < 4; ++i) cmd.tau[i] = std::clamp(x1[7 + i], -brake_torque(max_torque_), max_torque_);
    last_ = cmd;
    have_cmd_ = true;

    // przesunięcie o jeden węzeł (okres = krok horyzontu), z przesunięciem początku układu
    double xk[NX], uk[NU];
    auto shift_x = [&](int from, int to) {
      get(from, "x", xk);
      xk[0] -= x1[0];
      xk[1] -= x1[1];
      set(to, "x", xk);
    };
    for (int k = 0; k <= N - 2; ++k) {
      shift_x(k + 1, k);
      get(k + 1, "u", uk);
      set(k, "u", uk);
    }
    shift_x(N, N - 1);
    shift_x(N, N);
    get(N - 2, "u", uk);
    set(N - 1, "u", uk);
  } else {
    // jak w DV_NMPC.m: trzymaj ostatnią komendę, a solver zasiej od nowa z referencji
    const int status = cmd.status;
    if (have_cmd_) cmd = last_;
    else { cmd.delta = x.delta; cmd.tau = {0, 0, 0, 0}; }
    cmd.status = status;
    seed();
  }
  prev_tau_ = cmd.tau;
  return cmd;
}

}  // namespace putm::dv
