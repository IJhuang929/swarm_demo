#!/usr/bin/env python3
# TEST-ONLY helper: non-interactive stand-in for leader_pose_node's s/k/g/l
# keys, so staleness/failsafe/resume timing can be driven from a shell
# script instead of a human pressing keys on a getch() TTY.
#
# Publishes the same global (unnamespaced) std_msgs/Int32 topics leader_pose
# uses (/uav_start, /uav_kill, /uav_resume, /uav_land).
#
# kill/resume/land are one-shot pulses in leader_pose_node.cpp (the local
# kill_all_drone/resume_all_drone/land_all_drone var is reset to 0 right
# after publishing each loop iteration, so it only reads 1 for a single
# 100Hz tick) -- velocity_cbf_generator_node.cpp's resume_cb only resets its
# edge-trigger latch (resume_latched) when it later sees a 0 message, so a
# publisher that bursts 1 and then simply stops (leaving no publisher on the
# topic at all) permanently leaves the subscriber's last-known value stuck
# at 1 and never re-arms the latch for a future resume. So: burst 1 briefly,
# then follow with a 0 burst before exiting, matching the real one-shot
# pulse shape instead of a stuck-high signal.
#
# start is different: start_all_drone is never reset to 0 in
# leader_pose_node.cpp (it's a persistent gate once set), so no trailing 0
# is sent for it.
#
# Usage: test_fake_uav_control_pub.py start|kill|resume|land
import sys
import rospy
from std_msgs.msg import Int32

TOPICS = {
    'start': '/uav_start',
    'kill': '/uav_kill',
    'resume': '/uav_resume',
    'land': '/uav_land',
}
ONE_SHOT_PULSE = {'kill', 'resume', 'land'}  # start is persistent, see above


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in TOPICS:
        print(f"usage: {sys.argv[0]} start|kill|resume|land", file=sys.stderr)
        sys.exit(1)

    action = sys.argv[1]
    topic = TOPICS[action]

    rospy.init_node('test_fake_uav_control_pub', anonymous=True)
    pub = rospy.Publisher(topic, Int32, queue_size=10)

    # Burst for ~2s at 10Hz so a subscriber that connects slightly late
    # (e.g. mav_onboard_test.launch nodes still coming up) still sees it,
    # matching how leader_pose_node continuously republishes at 100Hz.
    rate = rospy.Rate(10)
    for _ in range(20):
        if rospy.is_shutdown():
            break
        pub.publish(Int32(data=1))
        rate.sleep()

    rospy.loginfo("[fake uav control] published %s=1 on %s", action, topic)

    if action in ONE_SHOT_PULSE:
        for _ in range(20):
            if rospy.is_shutdown():
                break
            pub.publish(Int32(data=0))
            rate.sleep()
        rospy.loginfo("[fake uav control] published %s=0 on %s (pulse reset)", action, topic)


if __name__ == '__main__':
    main()
