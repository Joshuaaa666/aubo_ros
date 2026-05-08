
cd /home/lingao/Desktop/sdk_ros

source devel/setup.bash

roslaunch aubo_vision vision_rviz.launch

rosrun data_generation get_fruit_centroid

/fruit_roi_points（点云）
/fruit_centroid（质心）

roslaunch aubo_vision gazebo_view.launch
#  一键启动 Gazebo + MoveIt + RViz
roslaunch aubo_moveit_config gazebo_moveit.launch

  使用流程                                                                      
                                                                                
  # 1. 启动仿真                                                                 
  roslaunch aubo_moveit_config gazebo_moveit.launch                
  #  机械臂前部分往下掉且机械臂一直在抖动             
                                                                                
  # 2. 用你的方式发布点云到 /fruit_roi_points（Octomap 自动更新）               
                                                                                
  # 3. 运行规划 demo                                                            
  rosrun aubo_vision plan_to_centroid.py
                                           