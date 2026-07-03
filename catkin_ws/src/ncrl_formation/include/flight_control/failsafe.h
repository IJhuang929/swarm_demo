#ifndef FLIGHT_CONTROL_FAILSAFE_H
#define FLIGHT_CONTROL_FAILSAFE_H

#include <ros/ros.h>
#include <mavros_msgs/SetMode.h>
#include <string>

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

#endif
