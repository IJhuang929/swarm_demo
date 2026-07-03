#!/usr/bin/env python
# Publish a formation change command (spec 4.3).
# Usage: rosrun flight_control send_formation_cmd.py dx1 dy1 dx2 dy2
import sys
import rospy
from std_msgs.msg import Float32MultiArray

if __name__ == "__main__":
    if len(sys.argv) != 5:
        print("Usage: send_formation_cmd.py dx1 dy1 dx2 dy2")
        sys.exit(1)

    values = [float(a) for a in sys.argv[1:5]]

    rospy.init_node("send_formation_cmd", anonymous=True)
    pub = rospy.Publisher("/formation_cmd", Float32MultiArray, queue_size=1, latch=True)
    rospy.sleep(0.5)  # give the publisher time to connect before sending

    msg = Float32MultiArray(data=values)
    pub.publish(msg)
    rospy.loginfo("sent formation_cmd: %s", values)
    rospy.sleep(0.5)  # keep node alive long enough for the latched message to land
