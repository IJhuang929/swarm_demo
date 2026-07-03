#!/usr/bin/env python3
# TEST-ONLY helper: fake mavros/set_mode + mavros/cmd/arming services that
# always succeed, so fail-safe/offboard/arm log lines are observable without
# a real or SITL flight controller. Run one instance per MAV namespace.
import rospy
from mavros_msgs.srv import SetMode, SetModeResponse, CommandBool, CommandBoolResponse


def handle_set_mode(req):
    rospy.loginfo("[fake mavros] set_mode -> %s", req.custom_mode)
    return SetModeResponse(mode_sent=True)


def handle_arming(req):
    rospy.loginfo("[fake mavros] arming -> %s", req.value)
    return CommandBoolResponse(success=True, result=0)


if __name__ == '__main__':
    rospy.init_node('test_fake_mavros_services', anonymous=True)
    rospy.Service('mavros/set_mode', SetMode, handle_set_mode)
    rospy.Service('mavros/cmd/arming', CommandBool, handle_arming)
    rospy.spin()
