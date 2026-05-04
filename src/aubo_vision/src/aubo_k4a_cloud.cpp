#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <k4a/k4a.hpp>

#include <chrono>
#include <limits>
#include <string>

namespace {

k4a_depth_mode_t parseDepthMode(const std::string& mode) {
    if (mode == "WFOV_2X2BINNED") {
        return K4A_DEPTH_MODE_WFOV_2X2BINNED;
    }
    if (mode == "NFOV_2X2BINNED") {
        return K4A_DEPTH_MODE_NFOV_2X2BINNED;
    }
    return K4A_DEPTH_MODE_NFOV_UNBINNED;
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "aubo_k4a_cloud");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");

    int device_index = 0;
    std::string frame_id = "camera_link";
    std::string depth_mode_str = "NFOV_UNBINNED";
    int fps = 30;

    pnh.param("device_index", device_index, device_index);
    pnh.param("frame_id", frame_id, frame_id);
    pnh.param("depth_mode", depth_mode_str, depth_mode_str);
    pnh.param("fps", fps, fps);

    if (k4a::device::get_installed_count() == 0) {
        ROS_ERROR("No Azure Kinect device found.");
        return 1;
    }

    k4a::device device = k4a::device::open(device_index);

    k4a_device_configuration_t config = K4A_DEVICE_CONFIG_INIT_DISABLE_ALL;
    config.depth_mode = parseDepthMode(depth_mode_str);
    config.color_resolution = K4A_COLOR_RESOLUTION_OFF;
    config.camera_fps = (fps >= 30) ? K4A_FRAMES_PER_SECOND_30 : K4A_FRAMES_PER_SECOND_15;
    config.synchronized_images_only = false;

    device.start_cameras(&config);

    k4a::calibration calibration = device.get_calibration(config.depth_mode, config.color_resolution);
    k4a::transformation transformation(calibration);

    ros::Publisher pub = pnh.advertise<sensor_msgs::PointCloud2>("points", 1);
    ros::Rate rate(static_cast<double>(fps));

    while (ros::ok()) {
        k4a::capture capture;
        if (!device.get_capture(&capture, std::chrono::milliseconds(100))) {
            ros::spinOnce();
            rate.sleep();
            continue;
        }

        k4a::image depth = capture.get_depth_image();
        if (!depth) {
            ros::spinOnce();
            rate.sleep();
            continue;
        }

        const int width = depth.get_width_pixels();
        const int height = depth.get_height_pixels();
        k4a::image point_cloud = k4a::image::create(
            K4A_IMAGE_FORMAT_CUSTOM,
            width,
            height,
            width * 3 * static_cast<int>(sizeof(int16_t)));

        transformation.depth_image_to_point_cloud(depth, K4A_CALIBRATION_TYPE_DEPTH, &point_cloud);

        sensor_msgs::PointCloud2 msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = frame_id;
        msg.height = static_cast<uint32_t>(height);
        msg.width = static_cast<uint32_t>(width);
        msg.is_dense = false;

        sensor_msgs::PointCloud2Modifier modifier(msg);
        modifier.setPointCloud2FieldsByString(1, "xyz");
        modifier.resize(static_cast<size_t>(width) * static_cast<size_t>(height));

        const int16_t* data = reinterpret_cast<const int16_t*>(point_cloud.get_buffer());
        const float nan = std::numeric_limits<float>::quiet_NaN();

        sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");

        const size_t count = static_cast<size_t>(width) * static_cast<size_t>(height);
        for (size_t i = 0; i < count; ++i, ++iter_x, ++iter_y, ++iter_z) {
            const int16_t x = data[3 * i + 0];
            const int16_t y = data[3 * i + 1];
            const int16_t z = data[3 * i + 2];

            if (z == 0) {
                *iter_x = nan;
                *iter_y = nan;
                *iter_z = nan;
                continue;
            }

            *iter_x = static_cast<float>(x) / 1000.0f;
            *iter_y = static_cast<float>(y) / 1000.0f;
            *iter_z = static_cast<float>(z) / 1000.0f;
        }

        pub.publish(msg);
        ros::spinOnce();
        rate.sleep();
    }

    device.stop_cameras();
    return 0;
}
