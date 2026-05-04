#include <ros/ros.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cstdio>
#include <cstdlib>
#include <regex>
#include <sstream>
#include <string>
#include <vector>

namespace {

bool runCommand(const std::string& command, std::string* output) {
    output->clear();
    FILE* pipe = popen(command.c_str(), "r");
    if (!pipe) {
        return false;
    }

    char buffer[1024];
    while (fgets(buffer, sizeof(buffer), pipe)) {
        output->append(buffer);
    }

    int status = pclose(pipe);
    return status != -1;
}

bool extractList(const std::string& line, const std::string& key, size_t expected_count, std::vector<double>* values) {
    const std::regex key_re("['\"]" + key + "['\"]\\s*:\\s*[\\[(]([^\\])]+)[\\])]", std::regex::icase);
    std::smatch match;
    if (!std::regex_search(line, match, key_re) || match.size() < 2) {
        return false;
    }

    const std::string list_text = match[1].str();
    std::regex number_re("[-+]?(?:\\d*\\.\\d+|\\d+)(?:[eE][-+]?\\d+)?");

    values->clear();
    for (std::sregex_iterator it(list_text.begin(), list_text.end(), number_re); it != std::sregex_iterator(); ++it) {
        values->push_back(std::stod(it->str()));
    }

    return values->size() >= expected_count;
}

bool parsePoseFromOutput(const std::string& output, std::vector<double>* pos, std::vector<double>* ori) {
    std::istringstream iss(output);
    std::string line;

    while (std::getline(iss, line)) {
        if (line.find("currrent waypoint=") == std::string::npos) {
            continue;
        }

        if (!extractList(line, "pos", 3, pos)) {
            return false;
        }
        if (!extractList(line, "ori", 4, ori)) {
            return false;
        }
        return true;
    }

    return false;
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "aubo_tf_bridge");
    ros::NodeHandle pnh("~");

    std::string script_path = "/home/lingao/Desktop/Python_sdk_linux/python_test/get_data.py";
    std::string base_frame = "base_link";
    std::string tool_frame = "gripper_to_plate";
    double rate_hz = 5.0;

    pnh.param("script_path", script_path, script_path);
    pnh.param("base_frame", base_frame, base_frame);
    pnh.param("tool_frame", tool_frame, tool_frame);
    pnh.param("rate_hz", rate_hz, rate_hz);

    tf2_ros::TransformBroadcaster broadcaster;
    ros::Rate rate(rate_hz);

    while (ros::ok()) {
        std::string output;
        const std::string command = "python2 " + script_path;

        if (!runCommand(command, &output)) {
            ROS_WARN_THROTTLE(2.0, "Failed to run python2 script.");
            rate.sleep();
            continue;
        }

        std::vector<double> pos;
        std::vector<double> ori;
        if (!parsePoseFromOutput(output, &pos, &ori)) {
            ROS_WARN_THROTTLE(2.0, "Failed to parse pose from python2 output.");
            rate.sleep();
            continue;
        }

        geometry_msgs::TransformStamped tf_msg;
        tf_msg.header.stamp = ros::Time::now();
        tf_msg.header.frame_id = base_frame;
        tf_msg.child_frame_id = tool_frame;
        tf_msg.transform.translation.x = pos[0];
        tf_msg.transform.translation.y = pos[1];
        tf_msg.transform.translation.z = pos[2];
        tf_msg.transform.rotation.w = ori[0];
        tf_msg.transform.rotation.x = ori[1];
        tf_msg.transform.rotation.y = ori[2];
        tf_msg.transform.rotation.z = ori[3];

        broadcaster.sendTransform(tf_msg);
        rate.sleep();
    }

    return 0;
}
