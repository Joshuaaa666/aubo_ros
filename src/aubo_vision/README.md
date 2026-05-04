# aubo_vision

This package publishes Azure Kinect depth point clouds and a TF bridge from Aubo base to tool using a Python2 script.

## Build

1. Install Azure Kinect SDK (k4a) and headers so CMake can find k4a::k4a.
2. Build the workspace:

```bash
cd /home/lingao/Desktop/sdk_ros
catkin_make
```

3. Source the workspace:

```bash
source /home/lingao/Desktop/sdk_ros/devel/setup.bash
```

## Run

```bash
roslaunch aubo_vision vision_rviz.launch
```

## Notes

- The TF bridge calls `python2` and parses the `currrent waypoint=...` line from get_data.py.
- Update the `script_path` param if the file moves.
- The static tool-to-camera transform is embedded in aubo_static_tf.cpp.
