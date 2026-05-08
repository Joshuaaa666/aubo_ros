#!/usr/bin/env python
# coding=utf-8

import sys
import readline
import os
import subprocess
import copy

import geometry_msgs.msg
import moveit_commander
import rospy
import tf2_ros
import tf2_geometry_msgs
from sensor_msgs.msg import JointState
from moveit_msgs.msg import RobotState as MoveItRobotState


class PlanToCentroid:
    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        self.robot = moveit_commander.RobotCommander()
        self.scene = moveit_commander.PlanningSceneInterface()
        self.move_group = moveit_commander.MoveGroupCommander("arm")

        self.planning_frame = rospy.get_param("~planning_frame", "base_link")
        self.ee_link = self.move_group.get_end_effector_link()

        self.latest_centroid = None
        self.centroid_sub = rospy.Subscriber(
            "/fruit_centroid", geometry_msgs.msg.PointStamped,
            self._centroid_cb)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.move_group.set_planning_time(5.0)
        self.move_group.set_num_planning_attempts(10)
        self.move_group.allow_replanning(True)
        self.move_group.set_planner_id("RRTConnect")

        # 诊断：确认规划管线已加载
        pid = self.move_group.get_planner_id()
        pl = self.move_group.get_planning_pipeline_id()
        rospy.loginfo("Planner ID: '%s', Pipeline: '%s'", pid, pl)
        if not pid or not pl:
            rospy.logwarn("Planning pipeline not loaded! Check OMPL config in launch file.")

        # 等待 joint_states 以确保 MoveIt 知道当前机器人状态
        rospy.loginfo("Waiting for joint_states from aubo_joint_state_bridge...")
        try:
            js_msg = rospy.wait_for_message('/joint_states', JointState, timeout=10.0)
            rospy.loginfo("Received joint_states with %d joints: %s",
                          len(js_msg.name), ', '.join(js_msg.name))
        except rospy.ROSException:
            rospy.logwarn("No joint_states received within 10s. Check aubo_joint_state_bridge.")

    def _centroid_cb(self, msg):
        self.latest_centroid = msg

    def _get_target_pose(self, x, y, z, frame_id):
        target = geometry_msgs.msg.PoseStamped()
        target.header.frame_id = frame_id
        target.header.stamp = rospy.Time(0)
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z

        # 使用当前末端执行器在 frame_id 坐标系下的实际姿态，
        # 避免硬编码 w=1.0 导致 TF 变换后姿态不自然
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                frame_id, self.ee_link, rospy.Time(0), rospy.Duration(0.5))
            target.pose.orientation = tf_stamped.transform.rotation
            rospy.loginfo("Using current ee orientation from '%s' -> '%s': (%.4f, %.4f, %.4f, %.4f)",
                          frame_id, self.ee_link,
                          target.pose.orientation.w,
                          target.pose.orientation.x,
                          target.pose.orientation.y,
                          target.pose.orientation.z)
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as e:
            rospy.logwarn("Could not get ee orientation from TF (%s), using identity.", e)
            target.pose.orientation.w = 1.0

        if frame_id != self.planning_frame:
            try:
                self.tf_buffer.can_transform(
                    self.planning_frame, frame_id, rospy.Time(0),
                    rospy.Duration(1.0))
                target = self.tf_buffer.transform(
                    target, self.planning_frame, rospy.Duration(1.0))
                rospy.loginfo("Transformed to %s: (%.4f, %.4f, %.4f)  orientation: (%.4f, %.4f, %.4f, %.4f)",
                              self.planning_frame,
                              target.pose.position.x,
                              target.pose.position.y,
                              target.pose.position.z,
                              target.pose.orientation.w,
                              target.pose.orientation.x,
                              target.pose.orientation.y,
                              target.pose.orientation.z)
            except (tf2_ros.LookupException,
                    tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as e:
                rospy.logerr("TF error: %s", e)
                return None
        return target

    def _plan_and_execute(self, target_pose):
        target_x = target_pose.pose.position.x
        target_y = target_pose.pose.position.y
        target_z = target_pose.pose.position.z
        rospy.loginfo("Planning to (%.4f, %.4f, %.4f) ...", target_x, target_y, target_z)

        # 用 SDK 计算目标关节角（逆运动学）
        ik_script = os.path.join(os.path.dirname(__file__), "compute_ik.py")
        try:
            out = subprocess.check_output(
                ["python2", ik_script, "%.6f" % target_x, "%.6f" % target_y, "%.6f" % target_z],
                stderr=subprocess.STDOUT)
            lines = out.decode().strip().split('\n')
            joint_vals = list(map(float, lines[-1].strip().split()))  # 取最后一行（目标关节角）
            rospy.loginfo("IK target joints: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]", *joint_vals)
        except (subprocess.CalledProcessError, OSError) as e:
            rospy.logerr("IK failed: %s", e)
            return

        # 诊断：当前规划器与起始关节
        rospy.loginfo("Planner: %s, pipeline: %s",
                      self.move_group.get_planner_id(),
                      self.move_group.get_planning_pipeline_id())
        current_joints = self.move_group.get_current_joint_values()
        if current_joints:
            rospy.loginfo("Current joints: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]", *current_joints)
        else:
            rospy.logwarn("Current joints empty — no robot state received yet!")

        # 让 MoveIt 使用最新 joint_states 作为起点
        self.move_group.clear_pose_targets()
        self.move_group.set_joint_value_target(joint_vals)
        self.move_group.set_planning_time(15.0)

        # 尝试规划（失败时自动清 Octomap 重试一次）
        for attempt in range(1, 3):
            success, plan, planning_time, error_code = self.move_group.plan()
            if success and plan.joint_trajectory.points:
                break
            rospy.logwarn("Attempt %d failed. error_code: %s", attempt, error_code)
            if attempt == 1:
                rospy.loginfo("Clearing Octomap and retrying...")
                self.clear_octomap()
                rospy.sleep(0.5)

        if not success or not plan.joint_trajectory.points:
            rospy.logerr("Planner gave up after 2 attempts. Try 'c' to clear Octomap, then 'p' again.")
            # 尝试用位置目标（让 MoveIt 自己算 IK）再试一次
            rospy.loginfo("Falling back to position target (MoveIt IK)...")
            self.move_group.clear_pose_targets()
            self.move_group.set_pose_target(target_pose)
            success, plan, planning_time, error_code = self.move_group.plan()
            if not success or not plan.joint_trajectory.points:
                rospy.logerr("All planning attempts failed.")
                return

        n_pts = len(plan.joint_trajectory.points)
        duration = plan.joint_trajectory.points[-1].time_from_start.to_sec()
        rospy.loginfo("Plan: %d points, %.2f s (check RViz for green trajectory)", n_pts, duration)

        confirm = input("Execute via SDK? [y/N]: ").strip().lower()
        if confirm == 'y':
            move_script = os.path.join(os.path.dirname(__file__),
                '../../data_generation/scripts/move_to_joints.py')
            try:
                args = ["python2", move_script] + ["%.10f" % v for v in joint_vals]
                subprocess.check_call(args)
                rospy.loginfo("SDK move succeeded!")
            except subprocess.CalledProcessError:
                rospy.logerr("SDK move failed.")
        else:
            rospy.loginfo("Skipped.")

    def plan_to_centroid(self):
        if not self.latest_centroid:
            rospy.logerr("No fruit centroid received yet.")
            return

        p = self.latest_centroid.point
        f = self.latest_centroid.header.frame_id
        rospy.loginfo("Using centroid: (%.4f, %.4f, %.4f) [%s]", p.x, p.y, p.z, f)

        target = self._get_target_pose(p.x, p.y, p.z, f)
        if target is None:
            return
        self._plan_and_execute(target)

    def clear_octomap(self):
        """清除 Octomap 障碍物，用于调试"""
        from std_srvs.srv import Empty
        try:
            rospy.wait_for_service('/clear_octomap', timeout=2.0)
            clear = rospy.ServiceProxy('/clear_octomap', Empty)
            clear()
            rospy.loginfo("Octomap cleared.")
        except (rospy.ROSException, rospy.ServiceException) as e:
            rospy.logwarn("Failed to clear octomap: %s", e)

    def check_collision(self, joint_vals):
        """检查关节配置是否碰撞"""
        from moveit_msgs.srv import GetStateValidity, GetStateValidityRequest
        rospy.wait_for_service('/check_state_validity', timeout=3.0)
        svc = rospy.ServiceProxy('/check_state_validity', GetStateValidity)
        req = GetStateValidityRequest()
        req.robot_state = self.robot.get_current_state()
        for i, name in enumerate(["shoulder_joint", "upperArm_joint", "foreArm_joint",
                                   "wrist1_joint", "wrist2_joint", "wrist3_joint"]):
            if name in req.robot_state.joint_state.name:
                idx = req.robot_state.joint_state.name.index(name)
                req.robot_state.joint_state.position[idx] = joint_vals[i]
        req.group_name = "arm"
        resp = svc(req)
        return resp.valid

    def plan_manual(self):
        try:
            x = float(input("  X (m): ").strip())
            y = float(input("  Y (m): ").strip())
            z = float(input("  Z (m): ").strip())
        except (ValueError, EOFError):
            rospy.logerr("Invalid coordinate.")
            return

        target = self._get_target_pose(x, y, z, self.planning_frame)
        if target is None:
            return
        self._plan_and_execute(target)

    def run(self):
        rospy.loginfo("=" * 50)
        rospy.loginfo("MoveIt Planning Demo")
        rospy.loginfo("  Planning frame: %s", self.planning_frame)
        rospy.loginfo("  End-effector:   %s", self.ee_link)
        rospy.loginfo("=" * 50)

        while not rospy.is_shutdown():
            if self.latest_centroid:
                p = self.latest_centroid.point
                f = self.latest_centroid.header.frame_id
                rospy.loginfo("Latest centroid: (%.4f, %.4f, %.4f) [%s]",
                              p.x, p.y, p.z, f)

            try:
                cmd = input("\n[p] centroid  [m] manual  [c] clear octomap  [q] quit: ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if cmd == 'q':
                break
            elif cmd == 'p':
                self.plan_to_centroid()
            elif cmd == 'm':
                self.plan_manual()
            elif cmd == 'c':
                self.clear_octomap()
            else:
                rospy.loginfo("Unknown command.")


if __name__ == "__main__":
    rospy.init_node("plan_to_centroid", anonymous=True)
    node = PlanToCentroid()
    node.run()
