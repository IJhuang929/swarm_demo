// Stage 0 verification executable (see project README, "Stage 0").
//
// Usage:
//   stage0_replay_test <leader_trajectory.csv>
//
// CSV format: t_sec,leader_x,leader_y,leader_z   (NED meters, one row per sample)
// Produce this file from a real ros2 bag of /vrpn_mocap/MAV1/pose via a
// small extraction script -- see scripts/bag_to_csv.py.
//
// Exit code 0 = every step had min_distance >= safety_radius AND every QP
// solved. Exit code 1 = a safety or solver violation was detected anywhere
// in the trajectory. Wire this into CI / a pre-flight checklist.

#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

#include "formation_cbf_core/cbf_qp_solver.hpp"
#include "formation_cbf_core/laplacian_consensus.hpp"

using namespace formation_cbf_core;

struct Sample {
  double t;
  Eigen::Vector3d leader_pos;
};

static std::vector<Sample> load_csv(const std::string& path) {
  std::vector<Sample> out;
  std::ifstream f(path);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::stringstream ss(line);
    std::string tok;
    std::vector<double> vals;
    while (std::getline(ss, tok, ',')) vals.push_back(std::stod(tok));
    if (vals.size() < 4) continue;
    out.push_back({vals[0], {vals[1], vals[2], vals[3]}});
  }
  return out;
}

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: " << argv[0] << " <leader_trajectory.csv>\n";
    return 2;
  }
  auto samples = load_csv(argv[1]);
  if (samples.size() < 2) {
    std::cerr << "need at least 2 rows in " << argv[1] << "\n";
    return 2;
  }

  // --- Formation + CBF setup (TODO: move these to ROS2 params later) ---
  FormationSlot left_wing{Eigen::Vector3d(-2.0, -1.5, 0.0)};
  FormationSlot right_wing{Eigen::Vector3d(-2.0, 1.5, 0.0)};

  // Heterogeneous airframes: MAV1 is a 250-class leader, MAV2/MAV3 are
  // 450-class followers. TODO: replace prop_plane_z_offset_m 0.0 placeholders
  // with your measured marker-to-propeller-plane distance for each frame.
  AirframeSpec leader_spec{/*prop_radius_m=*/0.09, /*prop_plane_z_offset_m=*/0.0};
  AirframeSpec follower_spec{/*prop_radius_m=*/0.13, /*prop_plane_z_offset_m=*/0.0};

  const double safety_margin_m = 0.5;
  const double vertical_multiplier = 1.4;
  const auto leader_follower_env = formation_cbf_core::combined_safety_envelope(
      follower_spec, leader_spec, safety_margin_m, vertical_multiplier);
  const auto follower_follower_env = formation_cbf_core::combined_safety_envelope(
      follower_spec, follower_spec, safety_margin_m, vertical_multiplier);

  CbfConfig cbf_cfg;
  cbf_cfg.alpha = 2.0;
  cbf_cfg.max_speed_mps = 2.0;
  const double kp = 1.0;  // simple P controller gain toward desired slot position

  HeadingFilter heading_filter(0.5);
  Eigen::Vector3d f1_pos = desired_follower_position(
      {samples[0].leader_pos, 0.0}, left_wing);
  Eigen::Vector3d f2_pos = desired_follower_position(
      {samples[0].leader_pos, 0.0}, right_wing);

  double min_distance_seen = 1e9;
  bool any_qp_failed = false;
  Eigen::Vector3d prev_leader_pos = samples[0].leader_pos;

  for (size_t i = 1; i < samples.size(); ++i) {
    const double dt = samples[i].t - samples[i - 1].t;
    if (dt <= 0.0) continue;

    const Eigen::Vector3d leader_vel = (samples[i].leader_pos - prev_leader_pos) / dt;
    prev_leader_pos = samples[i].leader_pos;
    heading_filter.update(leader_vel.head<2>(), dt);
    LeaderState leader{samples[i].leader_pos, heading_filter.heading_rad()};

    const Eigen::Vector3d f1_desired = desired_follower_position(leader, left_wing);
    const Eigen::Vector3d f2_desired = desired_follower_position(leader, right_wing);

    const Eigen::Vector3d f1_nominal_vel = kp * (f1_desired - f1_pos);
    const Eigen::Vector3d f2_nominal_vel = kp * (f2_desired - f2_pos);

    // MAV2 (f1) sees MAV1 (leader, 250-class) and MAV3 (f2, 450-class) as neighbors
    std::vector<Neighbor> f1_neighbors = {
        {leader.position - f1_pos, leader_vel - f1_nominal_vel, leader_follower_env},
        {f2_pos - f1_pos, f2_nominal_vel - f1_nominal_vel, follower_follower_env},
    };
    // MAV3 (f2) sees MAV1 (leader, 250-class) and MAV2 (f1, 450-class) as neighbors
    std::vector<Neighbor> f2_neighbors = {
        {leader.position - f2_pos, leader_vel - f2_nominal_vel, leader_follower_env},
        {f1_pos - f2_pos, f1_nominal_vel - f2_nominal_vel, follower_follower_env},
    };

    CbfResult f1_result = solve_safe_velocity(f1_nominal_vel, f1_neighbors, cbf_cfg);
    CbfResult f2_result = solve_safe_velocity(f2_nominal_vel, f2_neighbors, cbf_cfg);

    if (!f1_result.solved || !f2_result.solved) {
      any_qp_failed = true;
      std::cerr << "[t=" << samples[i].t << "] QP DID NOT SOLVE "
                << "(f1_solved=" << f1_result.solved
                << ", f2_solved=" << f2_result.solved << ")\n";
    }

    f1_pos += f1_result.safe_velocity * dt;
    f2_pos += f2_result.safe_velocity * dt;

    const double d_f1_leader = (f1_pos - leader.position).norm();
    const double d_f2_leader = (f2_pos - leader.position).norm();
    const double d_f1_f2 = (f1_pos - f2_pos).norm();
    min_distance_seen = std::min({min_distance_seen, d_f1_leader, d_f2_leader, d_f1_f2});

    std::cout << samples[i].t << ","
              << f1_pos.x() << "," << f1_pos.y() << "," << f1_pos.z() << ","
              << f2_pos.x() << "," << f2_pos.y() << "," << f2_pos.z() << ","
              << std::min({d_f1_leader, d_f2_leader, d_f1_f2}) << "\n";
  }

  std::cerr << "\n=== Stage 0 summary ===\n";
  std::cerr << "min pairwise distance over whole trajectory: " << min_distance_seen << " m\n";
  std::cerr << "leader-follower horizontal envelope: " << leader_follower_env.horizontal_radius_m
            << " m, follower-follower: " << follower_follower_env.horizontal_radius_m << " m\n";
  std::cerr << "any QP solver failure: " << (any_qp_failed ? "YES" : "no") << "\n";

  const double min_required = std::min(leader_follower_env.horizontal_radius_m,
                                        follower_follower_env.horizontal_radius_m);
  const bool ok = !any_qp_failed && (min_distance_seen >= min_required);
  std::cerr << (ok ? "PASS\n" : "FAIL\n");
  return ok ? 0 : 1;
}
