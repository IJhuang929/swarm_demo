#ifndef FLIGHT_CONTROL_FAILSAFE_H
#define FLIGHT_CONTROL_FAILSAFE_H

#include <ros/ros.h>
#include <mavros_msgs/SetMode.h>
#include <string>

// Shared staleness threshold (spec 4.7): how long a pose source (self,
// neighbor, or leader) can go without a fresh timestamp before it's treated
// as stale. Single source of truth so self/neighbor/leader freshness checks
// across formation_node.cpp and velocity_cbf_generator_node.cpp can't drift
// out of sync with each other.
const ros::Duration POSE_STALE_THRESHOLD(0.5);

// Unified fail-safe action (spec 4.7): drop the calling MAV out of OFFBOARD
// into PX4's native AUTO.LOITER (position hold), letting PX4 take over
// instead of trusting any more output from this software stack. No disarm
// here -- disarming mid-air free-falls the vehicle.
inline bool call_failsafe_hold(ros::ServiceClient& set_mode_client, const std::string& reason)
{
    mavros_msgs::SetMode hold_mode;
    hold_mode.request.custom_mode = "AUTO.LOITER";
    bool ok = set_mode_client.call(hold_mode) && hold_mode.response.mode_sent;
    if (ok) {
        ROS_WARN("fail-safe: AUTO.LOITER requested (%s)", reason.c_str());
    } else {
        ROS_WARN("fail-safe: AUTO.LOITER request FAILED (%s)", reason.c_str());
    }
    return ok;
}

// Manual land command: hand off to PX4's native AUTO.LAND (autonomous
// descent + touchdown detection + PX4-side disarm), same broadcast pattern
// as call_failsafe_hold(). Once a MAV leaves OFFBOARD for AUTO.LAND, this
// software's CBF collision avoidance no longer has authority over it --
// the operator is responsible for only triggering this once formation
// spacing is wide enough that independent PX4-controlled descents won't
// bring the MAVs together.
inline bool call_auto_land(ros::ServiceClient& set_mode_client, const std::string& reason)
{
    mavros_msgs::SetMode land_mode;
    land_mode.request.custom_mode = "AUTO.LAND";
    bool ok = set_mode_client.call(land_mode) && land_mode.response.mode_sent;
    if (ok) {
        ROS_WARN("land: AUTO.LAND requested (%s)", reason.c_str());
    } else {
        ROS_WARN("land: AUTO.LAND request FAILED (%s)", reason.c_str());
    }
    return ok;
}

#endif
