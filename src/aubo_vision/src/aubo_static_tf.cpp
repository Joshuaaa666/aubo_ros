#include <ros/ros.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <string>

int main(int argc, char** argv) {
    ros::init(argc, argv, "aubo_static_tf");
    ros::NodeHandle pnh("~");

    std::string tool_frame = "gripper_to_plate";
    std::string camera_frame = "camera_link";

    pnh.param("tool_frame", tool_frame, tool_frame);
    pnh.param("camera_frame", camera_frame, camera_frame);

    const double tx = -135.91254527050771 / 1000.0;
    const double ty = -51.733981386034912 / 1000.0;
    const double tz = -90.646138164038007 / 1000.0;

    tf2::Matrix3x3 rot(
        0.13551828522285903, 0.99077427969707599, 0.0010588016795823466,
       -0.99077376072521717, 0.13551964081471257, -0.0013349201705961042,
       -0.0014660929937864665, -0.0008681268295133869, 0.99999854846251723);

    tf2::Quaternion q;
    rot.getRotation(q);

    geometry_msgs::TransformStamped tf_msg;
    tf_msg.header.stamp = ros::Time::now();
    tf_msg.header.frame_id = tool_frame;
    tf_msg.child_frame_id = camera_frame;
    tf_msg.transform.translation.x = tx;
    tf_msg.transform.translation.y = ty;
    tf_msg.transform.translation.z = tz;
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();

    tf2_ros::StaticTransformBroadcaster broadcaster;
    broadcaster.sendTransform(tf_msg);

    ros::spin();
    return 0;
}
