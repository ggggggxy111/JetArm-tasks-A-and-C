#!/usr/bin/env python3
"""JetArm ROS1: initial pose -> simulated pick pose -> initial pose."""

import rospy
from hiwonder_interfaces.msg import MultiRawIdPosDur
from jetarm_sdk import bus_servo_control

TOPIC = "/controllers/multi_id_pos_dur"
MOVE_MS = 2500

# Values recorded on this JetArm by the user.
INITIAL = ((1, 500), (2, 700), (3, 100), (4, 100), (5, 500), (10, 0))

# The originally recorded ID2=300 is outside the confirmed 400..900 range.
# This repository uses 500. Verify the complete pose on the actual arm.
SIMULATED_PICK = ((1, 700), (2, 500), (3, 300), (4, 200), (5, 400), (10, 600))


def move(pub, name, pose):
    answer = input("Move to {}? Check clear space, then type YES: ".format(name))
    if answer.strip() != "YES":
        raise KeyboardInterrupt("Cancelled before {}".format(name))
    rospy.loginfo("Moving to %s: %s", name, pose)
    bus_servo_control.set_servos(pub, MOVE_MS, pose)
    rospy.sleep(MOVE_MS / 1000.0 + 0.7)


def main():
    rospy.init_node("jetarm_task_a_three_poses", anonymous=True)
    pub = rospy.Publisher(TOPIC, MultiRawIdPosDur, queue_size=1)

    end = rospy.Time.now() + rospy.Duration(10)
    while pub.get_num_connections() == 0 and not rospy.is_shutdown():
        if rospy.Time.now() >= end:
            raise RuntimeError("No subscriber for {}. Check the JetArm controller launch.".format(TOPIC))
        rospy.sleep(0.1)

    try:
        move(pub, "INITIAL", INITIAL)
        move(pub, "SIMULATED_PICK", SIMULATED_PICK)
        move(pub, "INITIAL", INITIAL)
    except (KeyboardInterrupt, rospy.ROSInterruptException) as exc:
        rospy.logwarn("Stopped: %s. No further commands will be sent.", exc)
        return
    rospy.loginfo("Three-pose demonstration complete.")


if __name__ == "__main__":
    main()
