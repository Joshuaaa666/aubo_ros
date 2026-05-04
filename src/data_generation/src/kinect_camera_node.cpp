#include "data_generation/kinect_camera.h"

#include <ros/ros.h>

int main(int argc, char** argv) {
    ros::init(argc, argv, "kinect_camera_node");
    ros::NodeHandle pnh("~");

    bool grab_frames = true;
    int rate_hz = 15;
    pnh.param("grab_frames", grab_frames, grab_frames);
    pnh.param("rate_hz", rate_hz, rate_hz);

    KinectCamera kinect;
    if (!kinect.initialize()) {
        ROS_ERROR("Kinect initialization failed.");
        return 1;
    }

    cv::Mat rgb;
    cv::Mat depth_color;
    cv::Mat aligned_depth;
    cv::Mat aligned_depth_color;

    ros::Rate rate(rate_hz > 0 ? rate_hz : 15);
    while (ros::ok()) {
        if (grab_frames) {
            if (!kinect.getNextFrame(rgb, depth_color, &aligned_depth, &aligned_depth_color)) {
                ROS_WARN_THROTTLE(5.0, "Failed to grab Kinect frames.");
            }
        }

        ros::spinOnce();
        rate.sleep();
    }

    kinect.shutdown();
    return 0;
}
