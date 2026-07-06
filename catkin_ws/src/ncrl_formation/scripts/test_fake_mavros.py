#!/usr/bin/env python3
# TEST-ONLY helper, distributed-topology test path: merges
# test_fake_mavros_state_pub.py + test_fake_mavros_services.py into one
# stateful process, so that a set_mode/arming service call is actually
# reflected back on mavros/state instead of being observable only via log
# lines. This lets a manual test observe e.g. "call /uav_kill -> within a
# couple seconds, rostopic echo -n1 MAV1/mavros/state shows mode:
# AUTO.LOITER" -- the two older scripts stay untouched since
# formation_cbf_no_fcu.launch still depends on them and their (stateless,
# log-only) behavior is sufficient for that single-machine test path.
#
# Advertises mavros/set_mode + mavros/cmd/arming (relative to the caller's
# namespace) and publishes mavros/state (or whatever topic is given)
# reflecting the most recent set_mode/arming call.
#
# Usage: test_fake_mavros.py <state_topic> [rate_hz]
import sys
import threading
import rospy
from mavros_msgs.msg import State
from mavros_msgs.srv import SetMode, SetModeResponse, CommandBool, CommandBoolResponse


class FakeMavros:
    def __init__(self):
        self.lock = threading.Lock()
        self.state = State()
        self.state.connected = True
        self.state.armed = False
        self.state.mode = "STABILIZED"

    def handle_set_mode(self, req):
        with self.lock:
            self.state.mode = req.custom_mode
        rospy.loginfo("[fake mavros] set_mode -> %s", req.custom_mode)
        return SetModeResponse(mode_sent=True)

    def handle_arming(self, req):
        with self.lock:
            self.state.armed = req.value
        rospy.loginfo("[fake mavros] arming -> %s", req.value)
        return CommandBoolResponse(success=True, result=0)

    def snapshot(self):
        with self.lock:
            msg = State()
            msg.connected = self.state.connected
            msg.armed = self.state.armed
            msg.mode = self.state.mode
            return msg


def main():
    topic = sys.argv[1]
    rate_hz = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0

    rospy.init_node('test_fake_mavros', anonymous=True)
    fake = FakeMavros()
    rospy.Service('mavros/set_mode', SetMode, fake.handle_set_mode)
    rospy.Service('mavros/cmd/arming', CommandBool, fake.handle_arming)
    pub = rospy.Publisher(topic, State, queue_size=10)

    rate = rospy.Rate(rate_hz)
    while not rospy.is_shutdown():
        msg = fake.snapshot()
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()


if __name__ == '__main__':
    main()
