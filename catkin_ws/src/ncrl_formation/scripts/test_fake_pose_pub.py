#!/usr/bin/env python3
# TEST-ONLY helper: publish a PoseStamped at a fixed position with a live
# header.stamp, to simulate one VRPN rigid body without real Motive/mocap.
# Usage: test_fake_pose_pub.py <topic> <x> <y> <z> [rate_hz]
import sys
import rospy
from geometry_msgs.msg import PoseStamped


def main():
    topic, x, y, z = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
    rate_hz = float(sys.argv[5]) if len(sys.argv) > 5 else 30.0
    rospy.init_node('test_fake_pose_pub', anonymous=True)
    pub = rospy.Publisher(topic, PoseStamped, queue_size=10)
    rate = rospy.Rate(rate_hz)
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.pose.position.x = x
    msg.pose.position.y = y
    msg.pose.position.z = z
    msg.pose.orientation.w = 1.0
    while not rospy.is_shutdown():
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()


if __name__ == '__main__':
    main()
