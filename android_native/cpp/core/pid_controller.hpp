#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/pid.py::PIDController
// ---------------------------------------------------------------------------
inline double interp_vec(double x, const std::vector<double>& xp, const std::vector<double>& fp) noexcept {
  if (xp.empty() || fp.empty()) return 0.0;
  if (xp.size() == 1 || x <= xp.front()) return fp.front();
  if (x >= xp.back()) return fp.back();
  for (size_t i = 0; i + 1 < xp.size(); ++i) {
    if (x <= xp[i + 1]) {
      const double dx = xp[i + 1] - xp[i];
      if (dx <= 0.0) return fp[i];
      return fp[i] + ((x - xp[i]) / dx) * (fp[i + 1] - fp[i]);
    }
  }
  return fp.back();
}

struct GainTable {
  std::vector<double> bp;
  std::vector<double> vals;

  GainTable() : bp{0.0}, vals{0.0} {}
  explicit GainTable(double scalar) : bp{0.0}, vals{scalar} {}
  GainTable(std::vector<double> b, std::vector<double> v) : bp(std::move(b)), vals(std::move(v)) {}

  double eval(double speed) const noexcept { return interp_vec(speed, bp, vals); }
};

class PIDController {
 public:
  double pos_limit = 1e308;
  double neg_limit = -1e308;
  double k_f = 0.0;
  double i_unwind_rate = 0.003;
  double i_rate = 0.01;
  double speed = 0.0;

  double p = 0.0;
  double i = 0.0;
  double d = 0.0;
  double f = 0.0;
  double control = 0.0;

  PIDController(GainTable kp,
                GainTable ki,
                double kf = 0.0,
                GainTable kd = GainTable(0.0),
                double pos_lim = 1e308,
                double neg_lim = -1e308,
                double rate = 100.0)
      : pos_limit(pos_lim),
        neg_limit(neg_lim),
        k_f(kf),
        i_unwind_rate(0.3 / rate),
        i_rate(1.0 / rate),
        kp_tab_(std::move(kp)),
        ki_tab_(std::move(ki)),
        kd_tab_(std::move(kd)) {
    reset();
  }

  double k_p() const noexcept { return kp_tab_.eval(speed); }
  double k_i() const noexcept { return ki_tab_.eval(speed); }
  double k_d() const noexcept { return kd_tab_.eval(speed); }
  double error_integral() const noexcept { return i / k_i(); }

  void reset() noexcept {
    p = 0.0;
    i = 0.0;
    d = 0.0;
    f = 0.0;
    control = 0.0;
  }

  double update(double error,
                double error_rate = 0.0,
                double speed_in = 0.0,
                bool override_active = false,
                double feedforward = 0.0,
                bool freeze_integrator = false) noexcept {
    speed = speed_in;
    p = error * k_p();
    f = feedforward * k_f;
    d = error_rate * k_d();

    if (override_active) {
      const double sgn = (i > 0.0) ? 1.0 : ((i < 0.0) ? -1.0 : 0.0);
      i -= i_unwind_rate * sgn;
    } else {
      const double i_next = i + error * k_i() * i_rate;
      const double ctrl = p + i_next + d + f;
      if (((error >= 0.0 && (ctrl <= pos_limit || i_next < 0.0)) ||
           (error <= 0.0 && (ctrl >= neg_limit || i_next > 0.0))) &&
          !freeze_integrator) {
        i = i_next;
      }
    }

    const double ctrl = p + i + d + f;
    control = std::clamp(ctrl, neg_limit, pos_limit);
    return control;
  }

 private:
  GainTable kp_tab_;
  GainTable ki_tab_;
  GainTable kd_tab_;
};

}  // namespace lp
