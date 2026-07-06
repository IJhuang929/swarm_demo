#include "formation_cbf_core/laplacian_consensus.hpp"
#include <cmath>

namespace formation_cbf_core {

double HeadingFilter::update(const Eigen::Vector2d& raw_vel_xy, double dt) {
  const double speed = raw_vel_xy.norm();
  if (speed > kMinSpeedForHeading) {
    const double raw_heading = std::atan2(raw_vel_xy.y(), raw_vel_xy.x());
    if (!initialized_) {
      heading_rad_ = raw_heading;
      initialized_ = true;
    } else {
      // first-order low-pass on the *unwrapped* angle difference
      double diff = std::atan2(std::sin(raw_heading - heading_rad_),
                                std::cos(raw_heading - heading_rad_));
      const double alpha = dt / (tau_ + dt);
      heading_rad_ += alpha * diff;
    }
  }
  // else: leader is ~stationary, keep last known heading so the V doesn't
  // spin around based on GPS/mocap noise while hovering.
  return heading_rad_;
}

Eigen::Vector3d desired_follower_position(const LeaderState& leader,
                                           const FormationSlot& slot) {
  const double c = std::cos(leader.heading_rad);
  const double s = std::sin(leader.heading_rad);
  Eigen::Matrix3d R;
  R << c, -s, 0,
       s,  c, 0,
       0,  0, 1;
  return leader.position + R * slot.body_frame_offset;
}

}  // namespace formation_cbf_core
