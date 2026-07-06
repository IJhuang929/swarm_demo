#pragma once
#include <Eigen/Dense>

namespace formation_cbf_core {

// Leader state as seen from mocap: position + a *filtered* heading.
// Filtering heading matters because a human flying MAV1 produces noisy
// instantaneous velocity; see Stage 0 discussion.
struct LeaderState {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  double heading_rad{0.0};  // yaw, filtered
};

// A single low-pass filter for heading, fed by raw leader velocity samples.
// Avoids the V-formation "jittering" when the leader is hovering / drifting.
class HeadingFilter {
 public:
  explicit HeadingFilter(double time_constant_s = 0.5) : tau_(time_constant_s) {}

  // dt in seconds, raw_vel_xy the instantaneous horizontal velocity estimate.
  double update(const Eigen::Vector2d& raw_vel_xy, double dt);

  double heading_rad() const { return heading_rad_; }

 private:
  double tau_;
  double heading_rad_{0.0};
  bool initialized_{false};
  static constexpr double kMinSpeedForHeading = 0.15;  // m/s, below this keep last heading
};

// Fixed offset (in the leader's body frame, NED) for each follower slot in
// a V formation. index 0 = left wing, index 1 = right wing, etc.
// TODO: tune spacing/angle for your actual field size and safety radius.
struct FormationSlot {
  Eigen::Vector3d body_frame_offset;  // e.g. (-2.0, 1.5, 0.0) = 2m behind, 1.5m right
};

// Rotates a body-frame offset into world (NED) frame using leader heading,
// then adds leader position -> desired world position for that follower.
Eigen::Vector3d desired_follower_position(const LeaderState& leader,
                                           const FormationSlot& slot);

}  // namespace formation_cbf_core
