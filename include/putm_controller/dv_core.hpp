#pragma once
// Część DV niezależna od ROS: trajektoria, okno referencji, limit prędkości, mapa kierownicy i solver.
// Port DV_TrajRef.m, DV_NMPC.m (stepImpl, dv_limit_vref) i dv_steer_map.m; zmiany tam trzeba przenieść tutaj.
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace putm::dv {

inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Interpolacja liniowa, poza zakresem trzyma skrajną wartość; x niemalejące.
inline double interp(const std::vector<double> &x, const std::vector<double> &y, double q) {
  if (q <= x.front()) return y.front();
  if (q >= x.back()) return y.back();
  const std::size_t i = std::upper_bound(x.begin(), x.end(), q) - x.begin();
  return y[i - 1] + (y[i] - y[i - 1]) * (q - x[i - 1]) / (x[i] - x[i - 1]);
}

// Stałe jak w dv_params() w DV_NMPC.m
constexpr double TAU_MIN = -50.0;           // rekuperacja, Nm na koło (jak w DV_NMPC.m)
constexpr double TAU_MAX = 9.8 * 11.0;      // nominalny moment silnika x przełożenie; DV_NMPC.m ma 100
constexpr double SAFETY = 0.8;
constexpr double AY_CAP = SAFETY * 1.4 * 9.81;

// Limit momentu z konfiguracji (Nm na koło) ogranicza napęd i rekuperację, a przez to osiągalne przyspieszenia.
inline double brake_torque(double max_torque) { return std::min(-TAU_MIN, max_torque); }
inline double accel_from_torque(double torque) { return SAFETY * 4 * torque / 0.198 / 280.0; }

// Ścieżka otwarta, start w (0,0) z kursem 0; za końcem 15 m prostej z v = 0.
struct Path {
  double path_len = 0, a_accel = 0, a_brake = 0;
  std::vector<double> s, x, y, yaw, kappa, v, wl, wr;

  bool valid() const { return s.size() > 2 && path_len > 0 && a_accel > 0 && a_brake > 0; }
  bool straight() const {
    return std::all_of(kappa.begin(), kappa.end(), [](double k) { return std::abs(k) < 1e-3; });
  }
  // Obcina profil do v_max i możliwości z limitu momentu; przejście wstecz pilnuje dohamowania do mety.
  void limit(double v_max, double max_torque) {
    a_accel = std::min(a_accel, accel_from_torque(max_torque));
    a_brake = std::min(a_brake, accel_from_torque(brake_torque(max_torque)));
    for (double &value : v) value = std::min(value, v_max);
    for (std::size_t k = v.size() - 1; k-- > 0;)
      v[k] = std::min(v[k], std::sqrt(v[k + 1] * v[k + 1] + 2 * a_brake * (s[k + 1] - s[k])));
    for (std::size_t k = 0; k + 1 < v.size(); ++k)
      v[k + 1] = std::min(v[k + 1], std::sqrt(v[k] * v[k] + 2 * a_accel * (s[k + 1] - s[k])));
  }
  // [path_len, a_accel, a_brake, wiersze po 8: s x y yaw kappa v w_left w_right]
  std::vector<double> pack() const {
    std::vector<double> d{path_len, a_accel, a_brake};
    for (std::size_t i = 0; i < s.size(); ++i)
      d.insert(d.end(), {s[i], x[i], y[i], yaw[i], kappa[i], v[i], wl[i], wr[i]});
    return d;
  }
  void add(const std::array<double, 8> &r) {
    s.push_back(r[0]); x.push_back(r[1]); y.push_back(r[2]); yaw.push_back(r[3]);
    kappa.push_back(r[4]); v.push_back(r[5]); wl.push_back(r[6]); wr.push_back(r[7]);
  }
  static Path unpack(const std::vector<double> &d) {
    Path p;
    if (d.size() < 3 || (d.size() - 3) % 8 != 0) return p;
    p.path_len = d[0]; p.a_accel = d[1]; p.a_brake = d[2];
    for (std::size_t i = 3; i < d.size(); i += 8) {
      std::array<double, 8> r;
      std::copy_n(d.begin() + i, 8, r.begin());
      p.add(r);
    }
    return p;
  }
  static Path load_csv(const std::string &file) {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("Brak pliku trajektorii: " + file);
    Path p;
    std::string line;
    std::getline(in, line);
    if (std::sscanf(line.c_str(), "# path_len=%lf a_accel=%lf a_brake=%lf", &p.path_len, &p.a_accel, &p.a_brake) != 3)
      throw std::runtime_error("Zły nagłówek: " + file);
    std::getline(in, line);  // nazwy kolumn
    while (std::getline(in, line)) {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream ss(line);
      std::array<double, 8> r;
      for (double &value : r)
        if (!(ss >> value)) throw std::runtime_error("Zły wiersz: " + file);
      p.add(r);
    }
    if (!p.valid()) throw std::runtime_error("Pusta trajektoria: " + file);
    return p;
  }
};

constexpr int NODES = 21;  // N = 20 po 0.1 s
constexpr double TS = 0.1;

struct Node { double s, x, y, yaw, kappa, v, wl, wr; };
using Window = std::array<Node, NODES>;

// Port DV_TrajRef: rzut na linię blisko poprzedniego s i profil prędkości od bieżącej vx.
class Reference {
 public:
  double s0 = 0, e_n = 0;

  void reset() { s0 = 0; e_n = 0; }  // przejęcie zawsze na początku trajektorii

  Window window(const Path &p, double X, double Y, double yaw, double vx) {
    project(p, X, Y, vx);
    const double psi0 = interp(p.s, p.yaw, s0);
    e_n = -std::sin(psi0) * (X - interp(p.s, p.x, s0)) + std::cos(psi0) * (Y - interp(p.s, p.y, s0));

    const double ds = 0.1;
    double v_top = std::max(vx, 1.0);
    for (double value : p.v) v_top = std::max(v_top, value);
    const int n = static_cast<int>((v_top * 2.0 + 1.0) / ds) + 1;
    std::vector<double> d(n), v(n), time(n, 0.0);
    v[0] = std::max(vx, 0.0);
    for (int i = 1; i < n; ++i) {
      d[i] = i * ds;
      const double target = interp(p.s, p.v, s0 + d[i]);
      const double prev_target = interp(p.s, p.v, s0 + d[i - 1]);
      if (v[i - 1] <= prev_target + 1e-9)
        v[i] = std::min(target, std::sqrt(v[i - 1] * v[i - 1] + 2 * p.a_accel * ds));
      else
        v[i] = std::max(target, std::sqrt(std::max(v[i - 1] * v[i - 1] - 2 * p.a_brake * ds, 0.0)));
      time[i] = time[i - 1] + 2 * ds / std::max(v[i - 1] + v[i], 1e-3);
    }

    Window w;
    double shift = 0;
    for (int k = 0; k < NODES; ++k) {
      const double dk = interp(time, d, k * TS);
      const double s = s0 + dk;
      double psi = interp(p.s, p.yaw, s);
      if (k == 0) shift = wrap(psi - yaw) + yaw - psi;  // kurs rozwinięty blisko kursu bolidu
      w[k] = {s, interp(p.s, p.x, s), interp(p.s, p.y, s), psi + shift, interp(p.s, p.kappa, s),
              interp(d, v, dk), interp(p.s, p.wl, s), interp(p.s, p.wr, s)};
    }
    return w;
  }

 private:
  void project(const Path &p, double X, double Y, double vx) {
    const int n = static_cast<int>(p.s.size()) - 1;
    const double step = p.s[1] - p.s[0];
    const int first = static_cast<int>(s0 / step);
    const int from = std::max(first - static_cast<int>(std::ceil(2 / step)), 0);
    const int to = std::min(first + static_cast<int>(std::ceil((2 + 2 * TS * std::max(vx, 0.0)) / step)), n - 1);
    double best = INFINITY, best_s = s0;
    for (int i = from; i <= to; ++i) {
      const double bx = p.x[i + 1] - p.x[i], by = p.y[i + 1] - p.y[i];
      const double u = std::clamp(((X - p.x[i]) * bx + (Y - p.y[i]) * by) / (bx * bx + by * by), 0.0, 1.0);
      const double dist = std::hypot(X - p.x[i] - u * bx, Y - p.y[i] - u * by);
      if (dist < best) { best = dist; best_s = p.s[i] + u * step; }
    }
    s0 = best_s;
  }
};

inline std::array<double, NODES> limit_vref(const Window &w, double max_torque) {
  const double ax_acc = accel_from_torque(max_torque), ax_brake = accel_from_torque(brake_torque(max_torque));
  std::array<double, NODES> v;
  for (int k = 0; k < NODES; ++k)
    v[k] = std::min(std::max(w[k].v, 0.0), std::sqrt(AY_CAP / std::max(std::abs(w[k].kappa), 1e-6)));
  auto ds = [&w](int k) { return std::max(w[k + 1].s - w[k].s, 0.0); };
  for (int k = NODES - 2; k >= 0; --k) v[k] = std::min(v[k], std::sqrt(v[k + 1] * v[k + 1] + 2 * ax_brake * ds(k)));
  for (int k = 0; k < NODES - 1; ++k) v[k + 1] = std::min(v[k + 1], std::sqrt(v[k] * v[k] + 2 * ax_acc * ds(k)));
  return v;
}

// Pomiar z bolidu (dv_steering_table.csv): kąt kierownicy <-> średni kąt kół, rad, + w lewo.
class SteerMap {
 public:
  void load(const std::string &file) {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("Brak mapy kierownicy: " + file);
    std::string line;
    while (std::getline(in, line)) {
      double stw, left, right;
      if (std::sscanf(line.c_str(), "%lf,%lf,%lf", &stw, &left, &right) != 3) continue;
      stw_.push_back(stw * M_PI / 180.0);
      wheel_.push_back((left + right) / 2.0 * M_PI / 180.0);
    }
    if (stw_.size() < 2) throw std::runtime_error("Pusta mapa kierownicy: " + file);
  }
  double wheel(double stw) const { return interp(stw_, wheel_, stw); }
  double stw(double wheel) const { return interp(wheel_, stw_, wheel); }

 private:
  std::vector<double> stw_, wheel_;
};

}  // namespace putm::dv
