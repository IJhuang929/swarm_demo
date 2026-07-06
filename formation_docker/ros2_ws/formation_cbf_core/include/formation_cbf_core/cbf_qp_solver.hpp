#pragma once
#include <Eigen/Dense>
#include <vector>

namespace formation_cbf_core {

// Physical collision envelope of one airframe. `prop_radius_m` should be the
// tip-to-center radius of the propeller disc (the part that actually
// contacts another vehicle), NOT the frame's motor-to-motor "axis" size --
// e.g. a 450-class frame with 10" props: prop_radius_m ~= 0.127 m.
struct AirframeSpec {
  double prop_radius_m = 0.13;

  // Vertical offset (NED convention: "down" is positive z) from this
  // vehicle's mocap-tracked point (usually the marker cluster on the top
  // plate) DOWN TO its propeller plane. A 250-class frame and a 450-class
  // frame do NOT have the same marker-to-prop-plane distance (different
  // body/landing-gear height), so the raw mocap z-difference between two
  // vehicles systematically over- or under-estimates their true
  // propeller-plane clearance by this amount unless corrected -- see
  // prop_plane_relative_position() below.
  //
  // Measure with a ruler: distance from the marker mounting plane straight
  // down to the plane the propellers sweep through, on THIS vehicle.
  double prop_plane_z_offset_m = 0.0;
};

// Combined per-pair safety envelope, precomputed by the caller from the two
// vehicles' AirframeSpec (see combined_safety_envelope() below). Kept
// separate from AirframeSpec so a node only needs to know its own spec plus
// whatever the ground truth (mocap) tells it about neighbors' positions --
// it does not need to know neighbors' specs at runtime, the *combined*
// envelope is computed once at startup/param-load time.
struct SafetyEnvelope {
  double horizontal_radius_m = 1.5;  // combined prop clearance + margin, in XY
  double vertical_radius_m = 2.0;    // typically LARGER than horizontal: prop
                                      // downwash is dangerous well before
                                      // actual contact, so being "close but
                                      // offset in altitude" still needs a
                                      // bigger buffer than pure geometry
                                      // would suggest.
};

// own_spec/neighbor_spec + a shared margin (mocap jitter, control latency,
// engineering safety factor) -> the safety envelope to use for that pair.
// vertical_multiplier > 1.0 widens the vertical envelope beyond horizontal
// to account for downwash (see SafetyEnvelope::vertical_radius_m above).
inline SafetyEnvelope combined_safety_envelope(const AirframeSpec& own_spec,
                                                const AirframeSpec& neighbor_spec,
                                                double margin_m,
                                                double vertical_multiplier) {
  SafetyEnvelope env;
  env.horizontal_radius_m = own_spec.prop_radius_m + neighbor_spec.prop_radius_m + margin_m;
  env.vertical_radius_m = env.horizontal_radius_m * vertical_multiplier;
  return env;
}

// Corrects a mocap-reported relative position (tracked-point to
// tracked-point) into propeller-plane-to-propeller-plane relative position.
// Only the z-component changes. This MUST be applied before computing any
// collision-avoidance distance across airframes with different
// prop_plane_z_offset_m -- it should NOT be applied to the position used
// for V-formation geometry tracking (that one legitimately follows the
// tracked points, not the prop planes).
inline Eigen::Vector3d prop_plane_relative_position(const Eigen::Vector3d& mocap_relative_position,
                                                     const AirframeSpec& own_spec,
                                                     const AirframeSpec& neighbor_spec) {
  Eigen::Vector3d corrected = mocap_relative_position;
  corrected.z() += (neighbor_spec.prop_plane_z_offset_m - own_spec.prop_plane_z_offset_m);
  return corrected;
}

struct Neighbor {
  Eigen::Vector3d relative_position;  // neighbor_pos - self_pos
  Eigen::Vector3d relative_velocity;  // neighbor_vel - self_vel
  SafetyEnvelope envelope;            // THIS pair's combined safety envelope
};

struct CbfConfig {
  double alpha = 2.0;             // class-K gain, higher = more aggressive braking
  double max_speed_mps = 2.0;     // velocity output clamp per axis (simple box)
};

// Result of one QP solve. `solved == false` means osqp did NOT return an
// optimal solution (infeasible / max iter) -- this is the condition your
// Stage 0/2/3 test scripts must explicitly check for on every timestep.
struct CbfResult {
  Eigen::Vector3d safe_velocity{Eigen::Vector3d::Zero()};
  bool solved = false;
};

// Solves:  min  || u - u_nominal ||^2
//          s.t. for each neighbor i, using its OWN combined safety envelope
//               (horizontal_radius_m, vertical_radius_m):
//                 h_i(p) = p^T W_i p - 1,  W_i = diag(1/rh^2, 1/rh^2, 1/rv^2)
//                 -2*(W_i p)^T * u  <=  alpha * h_i(p) + 2*(W_i p)^T * relvel_i
// This is the standard quadratic-CBF formulation generalized from a sphere
// (single radius) to an axis-aligned ellipsoid, so vertical separation can
// be required to be larger than horizontal (downwash) and so each
// neighbor pair can have a DIFFERENT combined radius (heterogeneous
// airframes, e.g. 250-class leader + 450-class followers).
// Returns u_nominal unchanged (solved=true, trivially) if there are no
// neighbors at all.
CbfResult solve_safe_velocity(const Eigen::Vector3d& nominal_velocity,
                               const std::vector<Neighbor>& neighbors,
                               const CbfConfig& config);

}  // namespace formation_cbf_core
