#!/usr/bin/env python3
# TEST-ONLY helper: publish mavros_msgs/State with connected=true, so
# velocity_cbf_generator's "Wait for FCU connection" gate clears without a
# real or SITL flight controller.
# Usage: test_fake_mavros_state_pub.py <topic> [rate_hz]
import sys
import rospy
from mavros_msgs.msg import State


def main():
    topic = sys.argv[1]
    rate_hz = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    rospy.init_node('test_fake_mavros_state_pub', anonymous=True)
    pub = rospy.Publisher(topic, State, queue_size=10)
    rate = rospy.Rate(rate_hz)
    msg = State()
    msg.connected = True
    msg.armed = False
    msg.mode = "STABILIZED"
    while not rospy.is_shutdown():
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()


if __name__ == '__main__':
    main()
