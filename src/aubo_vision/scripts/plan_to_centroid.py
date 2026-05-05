#!/usr/bin/env python
# coding=utf-8

import sys
import readline

import geometry_msgs.msg
import moveit_commander
import rospy
import tf2_ros


class PlanToCentroid:
    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        self.robot = moveit_commander.RobotCommander()
        self.scene = moveit_commander.PlanningSceneInterface()
        self.move_group = moveit_commander.MoveGroupCommander("arm")

        self.planning_frame = rospy.get_param("~planning_frame",
                                              self.move_group.get_planning_frame())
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

    def _centroid_cb(self, msg):
        self.latest_centroid = msg

    def _get_target_pose(self, x, y, z, frame_id):
        target = geometry_msgs.msg.PoseStamped()
        target.header.frame_id = frame_id
        target.header.stamp = rospy.Time(0)
        target.pose.position.x = x
        target.pose.position.y = y
        target.pose.position.z = z
        target.pose.orientation.w = 1.0

        if frame_id != self.planning_frame:
            try:
                self.tf_buffer.can_transform(
                    self.planning_frame, frame_id, rospy.Time(0),
                    rospy.Duration(1.0))
                target = self.tf_buffer.transform(
                    target, self.planning_frame, rospy.Duration(1.0))
                rospy.loginfo("Transformed to %s: (%.4f, %.4f, %.4f)",
                              self.planning_frame,
                              target.pose.position.x,
                              target.pose.position.y,
                              target.pose.position.z)
            except (tf2_ros.LookupException,
                    tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as e:
                rospy.logerr("TF error: %s", e)
                return None
        return target

    def _plan_and_execute(self, target_pose):
        self.move_group.set_pose_target(target_pose)
        rospy.loginfo("Planning to (%.4f, %.4f, %.4f) ...",
                      target_pose.pose.position.x,
                      target_pose.pose.position.y,
                      target_pose.pose.position.z)

        success, plan, planning_time, error_code = self.move_group.plan()

        if not success or not plan.joint_trajectory.points:
            rospy.logerr("Planning failed (error code: %d)", error_code)
            return

        n_pts = len(plan.joint_trajectory.points)
        duration = plan.joint_trajectory.points[-1].time_from_start.to_sec()
        rospy.loginfo("Plan: %d points, %.2f s, planning time %.3f s",
                      n_pts, duration, planning_time)

        confirm = raw_input("Execute? [y/N]: ").strip().lower()
        if confirm == 'y':
            rospy.loginfo("Executing ...")
            result = self.move_group.execute(plan, wait=True)
            if result:
                rospy.loginfo("Execution succeeded.")
            else:
                rospy.logerr("Execution failed.")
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

    def plan_manual(self):
        try:
            x = float(raw_input("  X (m): ").strip())
            y = float(raw_input("  Y (m): ").strip())
            z = float(raw_input("  Z (m): ").strip())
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
                cmd = raw_input("\n[p] centroid  [m] manual  [q] quit: ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                break

            if cmd == 'q':
                break
            elif cmd == 'p':
                self.plan_to_centroid()
            elif cmd == 'm':
                self.plan_manual()
            else:
                rospy.loginfo("Unknown command.")


if __name__ == "__main__":
    rospy.init_node("plan_to_centroid", anonymous=True)
    node = PlanToCentroid()
    node.run()
