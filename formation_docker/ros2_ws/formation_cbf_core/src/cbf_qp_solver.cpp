#include "formation_cbf_core/cbf_qp_solver.hpp"
#include <OsqpEigen/OsqpEigen.h>
#include <algorithm>

namespace formation_cbf_core {

CbfResult solve_safe_velocity(const Eigen::Vector3d& nominal_velocity,
                               const std::vector<Neighbor>& neighbors,
                               const CbfConfig& config) {
  CbfResult result;

  if (neighbors.empty()) {
    result.safe_velocity = nominal_velocity.cwiseMax(-config.max_speed_mps)
                                            .cwiseMin(config.max_speed_mps);
    result.solved = true;
    return result;
  }

  const int n_vars = 3;              // u = [vx, vy, vz]
  const int n_ineq = static_cast<int>(neighbors.size());

  // Cost: 0.5 * u^T H u + f^T u,  with H = 2*I, f = -2*u_nominal
  Eigen::SparseMatrix<double> H(n_vars, n_vars);
  H.setIdentity();
  H = H * 2.0;
  Eigen::VectorXd f = -2.0 * nominal_velocity;

  // Inequality constraints: A * u <= b   (one row per neighbor)
  Eigen::SparseMatrix<double> A(n_ineq, n_vars);
  Eigen::VectorXd lower_bound(n_ineq);
  Eigen::VectorXd upper_bound(n_ineq);

  std::vector<Eigen::Triplet<double>> triplets;
  triplets.reserve(n_ineq * n_vars);

  for (int i = 0; i < n_ineq; ++i) {
    const Eigen::Vector3d& p = neighbors[i].relative_position;  // neighbor - self
    const Eigen::Vector3d& v = neighbors[i].relative_velocity;
    const double rh = neighbors[i].envelope.horizontal_radius_m;
    const double rv = neighbors[i].envelope.vertical_radius_m;

    // W = diag(1/rh^2, 1/rh^2, 1/rv^2); h(p) = p^T W p - 1
    const Eigen::Vector3d Wp(p.x() / (rh * rh), p.y() / (rh * rh), p.z() / (rv * rv));
    const double h = p.dot(Wp) - 1.0;

    // constraint row: -2*(W*p)^T * u  <=  alpha*h + 2*(W*p)^T*v
    for (int j = 0; j < n_vars; ++j) {
      triplets.emplace_back(i, j, -2.0 * Wp(j));
    }
    upper_bound(i) = config.alpha * h + 2.0 * Wp.dot(v);
    lower_bound(i) = -OsqpEigen::INFTY;
  }
  A.setFromTriplets(triplets.begin(), triplets.end());

  OsqpEigen::Solver solver;
  solver.settings()->setVerbosity(false);
  solver.settings()->setWarmStart(false);
  solver.data()->setNumberOfVariables(n_vars);
  solver.data()->setNumberOfConstraints(n_ineq);

  if (!solver.data()->setHessianMatrix(H)) return result;
  if (!solver.data()->setGradient(f)) return result;
  if (!solver.data()->setLinearConstraintsMatrix(A)) return result;
  if (!solver.data()->setLowerBound(lower_bound)) return result;
  if (!solver.data()->setUpperBound(upper_bound)) return result;

  if (!solver.initSolver()) return result;

  // NOTE: check this return value in every caller (Stage 0 through Stage 7).
  // "infeasible" here means the safety constraints could not be satisfied
  // simultaneously -- e.g. safety_margin_m / prop radii set too large for the formation
  // spacing, or two neighbors already violating the minimum distance.
  if (solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) {
    return result;
  }

  Eigen::VectorXd solution = solver.getSolution();
  Eigen::Vector3d u(solution(0), solution(1), solution(2));
  result.safe_velocity = u.cwiseMax(-config.max_speed_mps).cwiseMin(config.max_speed_mps);
  result.solved = true;
  return result;
}

}  // namespace formation_cbf_core
