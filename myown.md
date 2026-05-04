
cd /home/lingao/Desktop/sdk_ros

source devel/setup.bash

roslaunch aubo_vision vision_rviz.launch

rosrun data_generation get_fruit_centroid

/fruit_roi_points（点云）
/fruit_centroid（质心）

roslaunch aubo_vision gazebo_view.launch
#  一键启动 Gazebo + MoveIt + RViz
roslaunch aubo_moveit_config gazebo_moveit.launch