我用的是 GPT-5.2-Codex。  
下面是 `sdk_ros` 的简要结构说明 + 下一步计划，便于你转发给其他 AI。

**sdk_ros 现有结构与作用**
- src/aubo_vision  
  - 作用：RViz 可视化、TF 与关节桥接、Gazebo 基础启动  
  - 关键内容：  
    - `aubo_tf_bridge.cpp`：C++ 调 Python2 的 `get_data.py`，发布 `base_link -> tool0` TF  
    - `aubo_joint_state_bridge.cpp`：C++ 调 Python2，发布 `/joint_states`  
    - `aubo_static_tf.cpp`：发布手眼标定 `tool0 -> camera_link`  
    - `launch/vision_rviz.launch`：启动 RViz + TF/关节桥接（不打开相机）  
    - `launch/gazebo_view.launch`：仅 Gazebo 空场景 + 机器人模型  
    - `rviz/aubo_vision.rviz`：RViz 显示点云与模型  
- src/data_generation  
  - 作用：`get_fruit_centroid` 改成 ROS 节点，发布 ROI 点云 + 质心  
  - 关键内容：  
    - `src/get_fruit_centroid.cpp`：按 `s` 发布 `/fruit_roi_points` 与 `/fruit_centroid`  
    - `src/kinect_camera.cpp` / `include/data_generation/kinect_camera.h`：Kinect 点云采集与处理  
- src/aubo_description  
  - 作用：机器人 URDF / mesh  
  - 关键内容：  
    - `urdf/aubo_i5_gripper_camera.urdf.xacro`：机器人+夹爪+相机  
    - 已加入 `gazebo_ros_control` 插件与 transmission  
    - 已为 6 轴关节加了阻尼/摩擦（减少 Gazebo 抖动）  
- src/aubo_moveit_config  
  - 作用：MoveIt 配置  
  - 关键内容：  
    - `config/aubo_i5_gripper_camera.srdf`：规划组  
      - `arm` = 6 轴  
      - `gripper` = `gripper_finger1_joint` + `gripper_finger2_joint`  
      - `arm_with_gripper` = `base_link -> gripper_to_plate`  
      - 末端执行器 link 选 `gripper_to_plate`（稳定参考点）  
    - `config/gazebo_controllers.yaml`：Gazebo 控制器  
    - `config/moveit_controllers.yaml`：MoveIt 控制器映射  
    - `launch/gazebo_moveit.launch`：Gazebo + MoveIt + RViz 一键启动  
    - `launch/demo.launch`：纯 MoveIt + RViz（不进 Gazebo）

**当前已跑通**
- RViz 显示模型 + ROI 点云  
- Gazebo 可加载机器人  
- MoveIt 配置包已生成（需要安装 MoveIt 相关包）

**当前问题**
- MoveIt RViz 插件缺库：`libmoveit_robot_trajectory.so.0.9.15`  
  - 需安装：`ros-noetic-moveit` 等

**下一步要做**
1) 安装 MoveIt 依赖：  
   - `sudo apt install ros-noetic-moveit ros-noetic-moveit-ros-visualization ros-noetic-moveit-ros-planning ros-noetic-moveit-ros-move-group`  
2) 运行 Gazebo + MoveIt：  
   - `roslaunch aubo_moveit_config gazebo_moveit.launch`  
3) 若控制器加载失败，检查 `controller_manager` 日志并匹配关节名  
4) Gazebo 抖动若仍明显：加强阻尼/摩擦或用控制器保持姿态  

如果要继续，我可以：  
1) 修控制器加载问题  
2) 把真实机械臂的关节状态接到 MoveIt（真机规划）