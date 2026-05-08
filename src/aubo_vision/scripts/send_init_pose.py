#!/usr/bin/env python
# coding=utf-8

import rospy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from controller_manager_msgs.srv import ListControllers


def wait_for_controller_running(name, timeout_s):
    try:
        rospy.wait_for_service("/controller_manager/list_controllers", timeout=timeout_s)
    except rospy.ROSException:
        return False

    list_srv = rospy.ServiceProxy("/controller_manager/list_controllers", ListControllers)
    end_time = rospy.Time.now() + rospy.Duration(timeout_s)
    while not rospy.is_shutdown() and rospy.Time.now() < end_time:
        try:
            resp = list_srv()
        except rospy.ServiceException:
            rospy.sleep(0.2)
            continue
        for ctrl in resp.controller:
            if ctrl.name == name and ctrl.state == "running":
                return True
        rospy.sleep(0.2)
    return False


def main():
    rospy.init_node("send_init_pose", anonymous=True)

    controller_name = rospy.get_param("~controller_name", "arm_controller")
    topic = rospy.get_param("~topic", "/arm_controller/command")
    joint_names = rospy.get_param("~joint_names", [
        "shoulder_joint",
        "upperArm_joint",
        "foreArm_joint",
        "wrist1_joint",
        "wrist2_joint",
        "wrist3_joint",
    ])
    positions = rospy.get_param("~positions", [
        1.5895, -0.4545, -2.1783, -1.5664, -1.5630, 0.7595
    ])
    move_time = float(rospy.get_param("~move_time", 3.0))
    start_delay = float(rospy.get_param("~start_delay", 0.5))
    timeout = float(rospy.get_param("~wait_controller_timeout", 10.0))

    if len(joint_names) != len(positions):
        rospy.logerr("Init pose: joint_names and positions size mismatch.")
        return

    rospy.sleep(start_delay)

    if not wait_for_controller_running(controller_name, timeout):
        rospy.logerr("Init pose: controller '%s' not running.", controller_name)
        return

    pub = rospy.Publisher(topic, JointTrajectory, queue_size=1)
    rospy.sleep(0.2)

    msg = JointTrajectory()
    msg.joint_names = joint_names
    point = JointTrajectoryPoint()
    point.positions = positions
    point.time_from_start = rospy.Duration(move_time)
    msg.points = [point]

    # 平滑运动到目标位置，避免抖动
    rospy.loginfo("Moving to initial pose smoothly (%.1f sec)...", move_time)
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)

    # 等运动完成后再发一次保持指令
    rospy.sleep(move_time + 1.0)
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)
    rospy.loginfo("Initial pose achieved and holding.")


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
