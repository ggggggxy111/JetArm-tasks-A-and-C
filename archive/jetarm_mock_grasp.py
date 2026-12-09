#!/usr/bin/env python3
# JetArm ROS1 mock grasp demo.
# IMPORTANT: DRY_RUN is enabled by default. The pose values below are examples,
# not calibrated/safe values for every JetArm. Calibrate them on your own arm
# before setting DRY_RUN = False.

DRY_RUN = True

# User-confirmed gripper calibration: ID 10 is fully open at 0 and can hold a
# small green object around 500. All arm poses below still need verification.
POSES = [
    ("ready",       {1: 500, 2: 700, 3: 85,  4: 350, 5: 500, 10: 0}),
    ("approach",    {1: 500, 2: 560, 3: 160, 4: 80,  5: 500, 10: 0}),
    ("grip-close",  {1: 500, 2: 560, 3: 160, 4: 80,  5: 500, 10: 500}),
    ("lift",        {1: 500, 2: 700, 3: 85,  4: 350, 5: 500, 10: 500}),
    ("place-demo",  {1: 600, 2: 700, 3: 85,  4: 350, 5: 500, 10: 500}),
    ("grip-open",   {1: 600, 2: 700, 3: 85,  4: 350, 5: 500, 10: 0}),
    ("return-ready",{1: 500, 2: 700, 3: 85,  4: 350, 5: 500, 10: 0}),
]

MOVE_TOPIC = "/controllers/multi_id_pos_dur"
DURATION_MS = 1200


def print_plan():
    print("DRY RUN: no ROS messages sent; no servos will move.")
    print("This is only a sample sequence. Calibrate every pose before real use.")
    for name, pose in POSES:
        print(f"{name}: {pose}")


def run_robot():
    import rospy
    from hiwonder_interfaces.msg import MultiRawIdPosDur
    from jetarm_sdk import bus_servo_control

    rospy.init_node("jetarm_mock_grasp_demo")
    pub = rospy.Publisher(MOVE_TOPIC, MultiRawIdPosDur, queue_size=1)
    deadline = rospy.Time.now() + rospy.Duration(10.0)
    while pub.get_num_connections() == 0 and not rospy.is_shutdown() and rospy.Time.now() < deadline:
        rospy.sleep(0.1)
    if pub.get_num_connections() == 0:
        raise RuntimeError(f"No subscriber on {MOVE_TOPIC}. Start the JetArm SDK node first.")

    print("Real-arm mode. Keep hands clear; press Ctrl+C to stop this script.")
    if input("Type RUN only after checking the arm area and calibrated poses: ").strip() != "RUN":
        print("Cancelled; no motion commands sent.")
        return

    for name, pose in POSES:
        input(f"Ready for step '{name}'? Clear the arm area, then press Enter (Ctrl+C to abort): ")
        rospy.loginfo("Sending pose step: %s", name)
        bus_servo_control.set_servos(
            pub,
            DURATION_MS,
            tuple(pose.items()),
        )
        rospy.sleep(DURATION_MS / 1000.0 + 0.5)
    rospy.loginfo("Demo sequence finished.")


if __name__ == "__main__":
    if DRY_RUN:
        print_plan()
    else:
        run_robot()
