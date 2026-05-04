#include <ros/ros.h>
#include <sensor_msgs/JointState.h>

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

bool parseJointsFromOutput(const std::string& output, std::vector<double>* joints) {
    std::istringstream iss(output);
    std::string line;

    while (std::getline(iss, line)) {
        if (line.find("currrent waypoint=") == std::string::npos) {
            continue;
        }

        if (!extractList(line, "joint", 6, joints)) {
            return false;
        }
        return true;
    }

    return false;
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "aubo_joint_state_bridge");
    ros::NodeHandle pnh("~");

    std::string script_path = "/home/lingao/Desktop/Python_sdk_linux/python_test/get_data.py";
    double rate_hz = 5.0;

    std::vector<std::string> joint_names;
    joint_names.emplace_back("shoulder_joint");
    joint_names.emplace_back("upperArm_joint");
    joint_names.emplace_back("foreArm_joint");
    joint_names.emplace_back("wrist1_joint");
    joint_names.emplace_back("wrist2_joint");
    joint_names.emplace_back("wrist3_joint");

    pnh.param("script_path", script_path, script_path);
    pnh.param("rate_hz", rate_hz, rate_hz);
    pnh.getParam("joint_names", joint_names);

    ros::Publisher pub = pnh.advertise<sensor_msgs::JointState>("/joint_states", 5);
    ros::Rate rate(rate_hz);

    while (ros::ok()) {
        std::string output;
        const std::string command = "python2 " + script_path;

        if (!runCommand(command, &output)) {
            ROS_WARN_THROTTLE(2.0, "Failed to run python2 script.");
            rate.sleep();
            continue;
        }

        std::vector<double> joints;
        if (!parseJointsFromOutput(output, &joints)) {
            ROS_WARN_THROTTLE(2.0, "Failed to parse joints from python2 output.");
            rate.sleep();
            continue;
        }

        if (joints.size() < joint_names.size()) {
            ROS_WARN_THROTTLE(2.0, "Joint count mismatch: got %zu, need %zu", joints.size(), joint_names.size());
            rate.sleep();
            continue;
        }

        sensor_msgs::JointState msg;
        msg.header.stamp = ros::Time::now();
        msg.name = joint_names;
        msg.position.assign(joints.begin(), joints.begin() + static_cast<long>(joint_names.size()));

        pub.publish(msg);
        rate.sleep();
    }

    return 0;
}
