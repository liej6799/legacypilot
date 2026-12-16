#pragma once

#include <array>
#include <cmath>

namespace lp {

// ---------------------------------------------------------------------------
// Exact C++23 port of stock selfdrive/controls/lib/vehicle_model.py
// Dynamic bicycle model ("The Science of Vehicle Dynamics", M. Guiggiani)
// ---------------------------------------------------------------------------
inline constexpr double kAccelerationDueToGravity = 9.8;

struct VehicleModelParams {
  double mass = 1600.0;
  double rotational_inertia = 2500.0;
  double wheelbase = 2.7;
  double center_to_front = 1.2;
  double steer_ratio = 15.0;
  double steer_ratio_rear = 0.0;
  double tire_stiffness_front = 120000.0;
  double tire_stiffness_rear = 120000.0;
};

class VehicleModel {
 public:
  double m = 1600.0;
  double j = 2500.0;
  double l = 2.7;
  double aF = 1.2;
  double aR = 1.5;
  double chi = 0.0;
  double cF_orig = 120000.0;
  double cR_orig = 120000.0;
  double cF = 120000.0;
  double cR = 120000.0;
  double sR = 15.0;

  explicit VehicleModel(const VehicleModelParams& cp = {}) noexcept
      : m(cp.mass),
        j(cp.rotational_inertia),
        l(cp.wheelbase),
        aF(cp.center_to_front),
        aR(cp.wheelbase - cp.center_to_front),
        chi(cp.steer_ratio_rear),
        cF_orig(cp.tire_stiffness_front),
        cR_orig(cp.tire_stiffness_rear) {
    update_params(1.0, cp.steer_ratio);
  }

  void update_params(double stiffness_factor, double steer_ratio) noexcept {
    cF = stiffness_factor * cF_orig;
    cR = stiffness_factor * cR_orig;
    sR = steer_ratio;
  }

  double calc_slip_factor() const noexcept {
    return m * (cF * aF - cR * aR) / (l * l * cF * cR);
  }

  double curvature_factor(double u) const noexcept {
    const double sf = calc_slip_factor();
    return (1.0 - chi) / (1.0 - sf * u * u) / l;
  }

  double roll_compensation(double roll, double u) const noexcept {
    const double sf = calc_slip_factor();
    if (std::abs(sf) < 1e-6) {
      return 0.0;
    }
    return (kAccelerationDueToGravity * roll) / ((1.0 / sf) - u * u);
  }

  double calc_curvature(double sa, double u, double roll) const noexcept {
    return (curvature_factor(u) * sa / sR) + roll_compensation(roll, u);
  }

  double get_steer_from_curvature(double curv, double u, double roll) const noexcept {
    return (curv - roll_compensation(roll, u)) * sR * (1.0 / curvature_factor(u));
  }

  double get_steer_from_yaw_rate(double yaw_rate_des, double u, double roll) const noexcept {
    const double curv = yaw_rate_des / u;
    return get_steer_from_curvature(curv, u, roll);
  }

  double yaw_rate(double sa, double u, double roll) const noexcept {
    return calc_curvature(sa, u, roll) * u;
  }

  std::array<double, 2> kin_ss_sol(double sa, double u) const noexcept {
    return {
        (aR / sR / l * u) * sa,
        (1.0 / sR / l * u) * sa,
    };
  }

  void create_dyn_state_matrices(double u,
                                 std::array<std::array<double, 2>, 2>& A,
                                 std::array<std::array<double, 2>, 2>& B) const noexcept {
    A[0][0] = -(cF + cR) / (m * u);
    A[0][1] = -(cF * aF - cR * aR) / (m * u) - u;
    A[1][0] = -(cF * aF - cR * aR) / (j * u);
    A[1][1] = -(cF * aF * aF + cR * aR * aR) / (j * u);

    B[0][0] = (cF + chi * cR) / m / sR;
    B[0][1] = -kAccelerationDueToGravity;
    B[1][0] = (cF * aF - chi * cR * aR) / j / sR;
    B[1][1] = 0.0;
  }

  // Exact 2x2 linear solve for x = -A^{-1} B [sa, roll]^T
  std::array<double, 2> dyn_ss_sol(double sa, double u, double roll) const noexcept {
    std::array<std::array<double, 2>, 2> A{};
    std::array<std::array<double, 2>, 2> B{};
    create_dyn_state_matrices(u, A, B);
    const double rhs0 = -(B[0][0] * sa + B[0][1] * roll);
    const double rhs1 = -(B[1][0] * sa + B[1][1] * roll);
    const double det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    if (std::abs(det) < 1e-18) return {0.0, 0.0};
    return {
        (A[1][1] * rhs0 - A[0][1] * rhs1) / det,
        (-A[1][0] * rhs0 + A[0][0] * rhs1) / det,
    };
  }

  std::array<double, 2> steady_state_sol(double sa, double u, double roll) const noexcept {
    if (u > 0.1) return dyn_ss_sol(sa, u, roll);
    return kin_ss_sol(sa, u);
  }
};

}  // namespace lp
