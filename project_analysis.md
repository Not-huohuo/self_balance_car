# yahboomcar_ws 源码分析报告

> 分析范围：`src/` 目录下的全部 ROS 2 功能包（已排除 `build/`、`install/`、`log/`）。
> 结论口径：以本仓库中的 `package.xml`、`CMakeLists.txt`、`setup.py`、`launch/`、实际节点源码为依据。

---

## 一、总体概况

- 顶层目录：17 个
- ROS 2 功能包：**21 个**（`slam/` 目录下嵌套了 4 个 Cartographer 相关包）
- 主要技术栈：ROS 2（Foxy/Humble 风格）、Nav2、Cartographer、robot_localization、rf2o、OpenCV / MediaPipe
- 硬件形态：STM32V2 双轮差速底盘 + ESP32 Micro-ROS 下位机 + 2D 激光雷达 + IMU（+ 可选 ESP32 摄像头）

### 包构建类型一览

| 包名 | 构建类型 |
|---|---|
| laserscan_to_point_publisher | ament_python |
| rf2o_laser_odometry | ament_cmake |
| robot_localization | ament_cmake |
| robot_pose_publisher_ros2 | ament_cmake |
| yahboom_app_save_map | ament_python |
| yahboom_esp32_camera | ament_python |
| yahboom_esp32_mediapipe | ament_python |
| yahboom_esp32ai_car | ament_python |
| yahboom_web_savmap_interfaces | ament_cmake |
| yahboomcar_base_node | ament_cmake |
| yahboomcar_bringup | ament_python |
| yahboomcar_ctrl | ament_python |
| yahboomcar_description | ament_python |
| yahboomcar_laser | ament_python |
| yahboomcar_msgs | ament_cmake |
| yahboomcar_multi | ament_python |
| yahboomcar_nav | ament_python |
| slam/cartographer | cmake（纯 CMake 库） |
| slam/cartographer_ros/cartographer_ros | ament_cmake |
| slam/cartographer_ros/cartographer_ros_msgs | ament_cmake |
| slam/cartographer_ros/cartographer_rviz | ament_cmake |

---

## 二、功能包清单与核心职责

### 2.1 底盘与整车基础层

#### 1) yahboomcar_bringup（ament_python）— 整车基础 bringup

**核心职责**

- 整车启动主入口：IMU 姿态解算、EKF 融合、机器人模型加载、静态 TF、里程计 TF、速度缩放。
- 提供里程计标定（线性/角速度）、巡逻等扩展脚本。

**核心源文件**

- `src/yahboomcar_bringup/launch/yahboomcar_bringup_launch.py` —— **整车主入口 Launch**
- `src/yahboomcar_bringup/launch/yahboomcar_bringup_odomfuse_launch.py` —— rf2o + EKF 变体
- `src/yahboomcar_bringup/launch/yahboomcar_bringup_rf2olaunch.py` —— 仅 IMU/模型/TF/速度缩放
- `src/yahboomcar_bringup/yahboomcar_bringup/base_node.py` —— 订阅 `/odom_raw`，广播 `odom → base_footprint` TF
- `src/yahboomcar_bringup/yahboomcar_bringup/cmdvel2bl.py` —— `/cmd_vel` → `/cmd_vel_bl`，按 `mode` 缩放
- `src/yahboomcar_bringup/yahboomcar_bringup/odomrawtoodom.py` —— `/odom_raw` → `/odom` 话题重映射
- `src/yahboomcar_bringup/yahboomcar_bringup/patrol.py` —— 巡逻/航点行为
- `src/yahboomcar_bringup/yahboomcar_bringup/calibrate_linear.py`、`calibrate_angular.py` —— 里程计标定
- `src/yahboomcar_bringup/param/imu_filter_param.yaml` —— IMU 滤波参数
- `src/yahboomcar_bringup/rviz/yahboomcar.rviz` —— 底盘调试可视化

**可执行入口（setup.py）**

```
calibrate_linear, calibrate_angular, patrol, odomrawtoodom, base_node, cmdvel2bl
```

**cmdvel2bl 的 mode 缩放表**

| mode | 线速度倍数 | 角速度倍数 |
|---|---|---|
| `appslam` | 15.0 | 250.0 |
| `nav` | 50.0 | 225.0 |
| `slam` | 25.0 | 100.0 |
| 默认（default） | 45.0 | 200.0 |

---

#### 2) yahboomcar_base_node（ament_cmake）— 旧款 C++ 底盘节点

**核心职责**

- 旧款 X3 平台的 C++ 版 `odom_raw → TF` 节点（内部实现带里程计积分逻辑）。

**核心源文件**

- `src/yahboomcar_base_node/src/base_node_X3.cpp`
- `src/yahboomcar_base_node/CMakeLists.txt`（`add_executable(base_node_X3 ...)`）

**注意**

- 该包可执行文件名为 `base_node_X3`，**没有任何 launch 文件引用它**，属于历史遗留代码。
- 当前实际使用的是 `yahboomcar_bringup` 中的 Python `base_node`（只做 TF 转发，不做积分）。

---

#### 3) yahboomcar_description（ament_python）— 机器人模型与 TF 树

**核心职责**

- 提供 URDF、STL 网格、`robot_state_publisher` / `joint_state_publisher` 启动、`base_footprint → base_link` 静态 TF。
- 提供多机器人模型（robot1 / robot2）。

**核心源文件**

- `src/yahboomcar_description/launch/description_launch.py` —— 模型 + RSP + JSP + 静态 TF
- `src/yahboomcar_description/launch/display_launch.py` —— RViz 模型显示
- `src/yahboomcar_description/launch/description_multi_robot1.launch.py`
- `src/yahboomcar_description/launch/description_multi_robot2.launch.py`
- `src/yahboomcar_description/urdf/STM32-V2-V1.SLDASM.urdf` —— 主 URDF（SolidWorks 导出）
- `src/yahboomcar_description/urdf/STM32-V2-V1_robot1.urdf`、`..._robot2.urdf` —— 多机模型
- `src/yahboomcar_description/meshes/*.STL` —— base_link / Camera_Link / LWheel / RWheel 等网格
- `src/yahboomcar_description/rviz/stm32v2.rviz`

**关节结构**：`base_link`、左右轮（`LWheel_Link` / `RWheel_Link`）、`Camera_Link` 等；
启动时额外发布 `base_footprint → base_link`（z = 0.0335）。

---

#### 4) yahboomcar_msgs（ament_cmake）— 自定义消息

**核心职责**

- 为视觉/AI 功能包提供自定义消息接口。

**消息列表**

| 消息 | 字段 |
|---|---|
| `ImageMsg` | `int32 height, width, channels; uint8[] data` |
| `PointArray` | `geometry_msgs/Point[] points` |
| `Position` | `float32 anglex, angley, distance` |
| `Target` | `frame_id, stamp, scores, ptx, pty, distw, disth, centerx, centery` |
| `TargetArray` | `yahboomcar_msgs/Target[] data` |

**核心文件**

- `src/yahboomcar_msgs/CMakeLists.txt`
- `src/yahboomcar_msgs/msg/*.msg`

---

### 2.2 遥控与激光行为层

#### 5) yahboomcar_ctrl（ament_python）— 遥控输入

**核心职责**

- 手柄 / 键盘遥控，发布 `cmd_vel`、`JoyState`、`beep`，支持取消导航。

**核心源文件**

- `src/yahboomcar_ctrl/yahboomcar_ctrl/yahboom_joy.py` —— 手柄控制（`Joy` → `Twist`）
- `src/yahboomcar_ctrl/yahboomcar_ctrl/yahboom_keyboard.py` —— 键盘控制（直接发布 `/cmd_vel_bl`）
- `src/yahboomcar_ctrl/launch/yahboomcar_joy_launch.py` —— `joy_node` + `yahboom_joy`
- `src/yahboomcar_ctrl/setup.py`（另注册了 `yahboom_joy_R2`）

**主要话题**

- 发布：`cmd_vel`、`JoyState`、`beep`、`move_base/cancel`
- 订阅：`joy`

---

#### 6) yahboomcar_laser（ament_python）— 激光雷达反应式行为

**核心职责**

- 基于 `/scan` 的避障、目标跟随、安全预警；直接输出 `/cmd_vel_bl`，优先级高于上层导航。

**核心源文件**

- `src/yahboomcar_laser/yahboomcar_laser/laser_Avoidance.py` —— 前向/左右避障（PID 转向）
- `src/yahboomcar_laser/yahboomcar_laser/laser_Tracker.py` —— 激光目标跟随（线速度/角速度 PID）
- `src/yahboomcar_laser/yahboomcar_laser/laser_Warning.py` —— 距离预警 + 蜂鸣器
- `src/yahboomcar_laser/yahboomcar_laser/common.py` —— `SinglePID` 等公共控制工具

**关键参数**：`LaserAngle`、`ResponseDist`、`Switch`、`linear`、`angular`；均支持运行期动态改参（1 kHz 定时器刷新）。
**退出逻辑**：通过 `os.system("ros2 topic pub --once /cmd_vel_bl ...")` 强制发布零速。

---

### 2.3 导航 / SLAM / 定位层

#### 7) yahboomcar_nav（ament_python）— 导航与建图的应用启动中心

**核心职责**

- 提供 Nav2（DWB）导航、Cartographer / Gmapping / SLAM Toolbox 建图、Cartographer 纯定位、地图保存、停止车辆、App 目标点转发、位姿格式转换等。
- 提供 App/Web 场景的 XML 组合入口。

**核心源文件**

- 导航：
  - `src/yahboomcar_nav/launch/navigation_dwb_launch.py` —— 包装 `nav2_bringup/bringup_launch.py`
  - `src/yahboomcar_nav/launch/navigation_bringup_launch.py` —— 底盘 + EKF（同 bringup 包结构）
  - `src/yahboomcar_nav/launch/navigation_cartodwb_launch.py` —— Cartographer 定位 + Nav2 DWB
  - `src/yahboomcar_nav/launch/cartographer_bringup_launch.py` —— Nav2 与 Cartographer 定位的组合 bringup
  - `src/yahboomcar_nav/launch/cartographer_localization_launch.py` —— 仅地图服务器 + Cartographer 定位（移除 amcl）
- 建图：
  - `src/yahboomcar_nav/launch/map_cartographer_launch.py` → `cartographer_launch.py`
  - `src/yahboomcar_nav/launch/map_gmapping_launch.py`
  - `src/yahboomcar_nav/launch/map_slamtoolbox_launch.py`
  - `src/yahboomcar_nav/launch/occupancy_grid_launch.py`
- 定位：
  - `src/yahboomcar_nav/launch/localization_imu_odom.launch.py`
  - `src/yahboomcar_nav/launch/localization_imu_odom_without.launch.py`
- App/Web 入口：
  - `src/yahboomcar_nav/launch/map_cartographer_app_launch.xml`
  - `src/yahboomcar_nav/launch/navigation_dwb_app_launch.xml`
  - `src/yahboomcar_nav/launch/navigation_cartodwb_app_launch.xml`
  - `src/yahboomcar_nav/launch/map_gmapping_app_launch.xml`
- 功能节点：
  - `src/yahboomcar_nav/yahboomcar_nav/stop_car.py` —— 退出时发布零速停车
  - `src/yahboomcar_nav/yahboomcar_nav/stop_robot1_car.py`、`stop_robot2_car.py`
  - `src/yahboomcar_nav/yahboomcar_nav/app_send_goal.py` —— 订阅/转发 `/goal_pose`
  - `src/yahboomcar_nav/yahboomcar_nav/pose_transformer.py` —— `/tracked_pose` → `/amcl_pose`（PoseWithCovarianceStamped）
  - `src/yahboomcar_nav/yahboomcar_nav/cartographer_launch.py`、`map_cartographer_launch.py`（包内辅助模块）
- 参数与数据：
  - `src/yahboomcar_nav/params/dwb_nav_params.yaml`（默认）
  - `src/yahboomcar_nav/params/dwb_nav_params2.yaml`、`dwb_nav_params_withoutamcl.yaml`
  - `src/yahboomcar_nav/params/teb_nav_params.yaml`
  - `src/yahboomcar_nav/params/lds_2d.lua` —— Cartographer 建图配置（`tracking_frame: base_footprint`，`published_frame: odom`，`use_odometry: true`）
  - `src/yahboomcar_nav/params/robot1_nav_params.yaml`、`robot2_nav_params.yaml`
  - `src/yahboomcar_nav/maps/*.yaml|*.pgm|*.pbstream` —— 历史地图与 Cartographer 状态文件
  - `src/yahboomcar_nav/rviz/view.rviz`、`multi_nav.rviz`、`multi_cartonav.rviz`、`slam_toolbox.rviz`

**可执行入口（setup.py）**

```
stop_car, stop_robot1_car, stop_robot2_car, app_send_goal, pose_transformer
```

---

#### 8) yahboomcar_multi（ament_python）— 多机器人

**核心职责**

- 多机器人（robot1/robot2）命名空间下的底盘 bringup、导航、遥控、编队。
- 提供多机 EKF 参数、导航参数、地图。

**核心源文件**

- `src/yahboomcar_multi/launch/yahboomcar_bringup_multi.launch.xml` —— 机器人底盘基础 bringup
- `src/yahboomcar_multi/launch/navigation_bringup_multi.launch.xml` —— 多机导航 bringup
- `src/yahboomcar_multi/launch/bringup_launch.py`、`navigation_launch.py` —— 改造自 Nav2
- `src/yahboomcar_multi/launch/map_server_launch.py`
- `src/yahboomcar_multi/launch/robot1_amcl_launch.py`、`robot2_amcl_launch.py`
- `src/yahboomcar_multi/launch/robot1_navigation_dwb_launch.py`、`robot2_navigation_dwb_launch.py`
- `src/yahboomcar_multi/launch/robot1_localization_imu_odom.launch.py`、`robot2_...`
- `src/yahboomcar_multi/launch/test_tf_launch.py`
- `src/yahboomcar_multi/launch/yahboomcar_multi_joy_launch.py`
- `src/yahboomcar_multi/yahboomcar_multi/queue.py` —— 编队排队（发布 TF）
- `src/yahboomcar_multi/yahboomcar_multi/listenline.py` —— 编队跟随
- `src/yahboomcar_multi/yahboomcar_multi/multi_yahboom_joy.py`
- `src/yahboomcar_multi/yahboomcar_multi/multi_yahboom_keyboard.py`
- `src/yahboomcar_multi/param/ekf_robot1.yaml`、`ekf_robot2.yaml`、`ekf_yahboom.yaml`
- `src/yahboomcar_multi/param/robot1_nav_params.yaml`、`robot2_nav_params.yaml`、`robot1_amcl_params.yaml`、`robot2_amcl_params.yaml`
- `src/yahboomcar_multi/param/navigate_w_replanning_and_recovery.xml`
- `src/yahboomcar_multi/maps/yahboom_map.yaml` / `.pgm`

**多机 bringup 关键内容**

- 命名空间：`push-ros-namespace namespace="robot_name"`
- 节点：`cmdvel2bl`（mode=nav）、`imu_filter_madgwick_node`、`ekf_node`、`static_transform_publisher`
- 模型：include `description_multi_robot1/2.launch.py`

---

#### 9) robot_localization（ament_cmake）— 传感器融合

**核心职责**

- 提供 EKF / UKF / NavSat 状态估计节点；本工程主要使用 `ekf_node`。
- 当前配置融合 `/odom_raw`（速度 + yaw 角速度）与 `/imu/data`（yaw + yaw 角速度），并发布 TF。

**核心源文件**

- `src/robot_localization/src/ros_filter_types.cpp` —— 节点实例化
- `src/robot_localization/src/ros_filter.cpp` —— ROS 层参数/订阅/发布
- `src/robot_localization/src/ekf.cpp`、`ukf.cpp` —— 滤波器实现
- `src/robot_localization/src/filter_base.cpp`
- `src/robot_localization/src/navsat_transform.cpp`
- `src/robot_localization/include/robot_localization/*.hpp`
- `src/robot_localization/launch/ekf.launch.py` —— 启动 `ekf_node`，重映射 `/odometry/filtered → /odom`
- `src/robot_localization/launch/ukf.launch.py`
- `src/robot_localization/launch/navsat_transform.launch.py`
- `src/robot_localization/launch/dual_ekf_navsat_example.launch.py`
- `src/robot_localization/params/ekf3.yaml` —— 默认底盘 EKF 参数
- `src/robot_localization/params/ekfrfodom2.yaml` —— rf2o 变体
- 其他：`ekf.yaml`、`ekf1.yaml`、`ekf2.yaml`、`ekfrfodom.yaml`、`ukf.yaml`

**ekf3.yaml 关键配置**

- `two_d_mode: true`
- `odom0: /odom_raw`，`odom0_differential: true`，仅使用速度与 yaw 角速度
- `imu0: /imu/data`，`imu0_relative: true`，仅使用 yaw 与 yaw 角速度，`remove_gravitational_acceleration: true`
- `world_frame: odom`，`base_link_frame: base_footprint`
- `publish_tf: true`，频率 30 Hz

---

#### 10) rf2o_laser_odometry（ament_cmake）— 纯激光里程计

**核心职责**

- 利用相邻两帧 2D 激光数据估算平面运动，输出 `/odom_rf2o`。
- 本工程配置 `publish_tf: False`，通常与 EKF 联合使用。

**核心源文件**

- `src/rf2o_laser_odometry/src/CLaserOdometry2D.cpp` —— 核心算法
- `src/rf2o_laser_odometry/src/CLaserOdometry2DNode.cpp` —— ROS 2 节点封装
- `src/rf2o_laser_odometry/include/rf2o_laser_odometry/CLaserOdometry2D.hpp`
- `src/rf2o_laser_odometry/include/rf2o_laser_odometry/CLaserOdometry2DNode.hpp`
- `src/rf2o_laser_odometry/launch/rf2o_laser_odometry.launch.py` —— 参数：`laser_scan_topic=/scan`、`odom_topic=/odom_rf2o`、`freq=10.0`、`base_frame_id=base_footprint`

---

#### 11) slam/cartographer（cmake）— Cartographer 核心库

**核心职责**

- Google Cartographer 纯 C++ 算法库（无 ROS 依赖），被 `cartographer_ros` 链接。

**核心源文件 / 目录**

- `src/slam/cartographer/cartographer/mapping/*` —— 前端/后端、位姿图、子图
- `src/slam/cartographer/cartographer/sensor/*` —— 传感器数据处理
- `src/slam/cartographer/cartographer/io/*` —— pbstream / 地图序列化
- `src/slam/cartographer/configuration_files/trajectory_builder_2d.lua`
- `src/slam/cartographer/configuration_files/map_builder.lua`、`pose_graph.lua`

---

#### 12) slam/cartographer_ros/cartographer_ros（ament_cmake）— Cartographer ROS 2 封装

**核心职责**

- 提供建图/定位节点、占据栅格发布、pbstream 工具、RViz 配置。

**核心可执行**

| 可执行 | 源文件 | 作用 |
|---|---|---|
| `cartographer_node` | `.../src/node_main.cpp` | 在线 SLAM / 定位主节点 |
| `cartographer_occupancy_grid_node` | `.../src/occupancy_grid_node_main.cpp` | 发布 `/map` 占据栅格 |
| `cartographer_offline_node` | `.../src/offline_node_main.cpp` | 离线跑 bag |
| `cartographer_assets_writer` | `.../src/assets_writer_main.cpp` | 导出资源 |
| `cartographer_pbstream_map_publisher` | `.../src/pbstream_map_publisher_main.cpp` | 读取 pbstream 发布地图 |
| `cartographer_pbstream_to_ros_map` | `.../src/pbstream_to_ros_map_main.cpp` | pbstream 转 ROS 地图 |
| `cartographer_rosbag_validate` | `.../src/rosbag_validate_main.cpp` | bag 校验 |
| `set_initpose_from_rviz` | `.../src/set_initpose_main.cpp` | 从 RViz 设置初始位姿 |
| `trajector_state_node` | `.../src/trajectory_state_client.cpp` | 轨迹状态查询 |

**关键配置**

- `.../configuration_files/ros1_backpack_2d_localization_imu_odom.lua` —— 本工程常用定位配置
- `.../configuration_files/ros1_backpack_2d_localization_imu_odom_without.lua`
- `.../configuration_files/ros1_backpack_2d_localization_imu_odom_robot1.lua` / `_robot2.lua`
- `.../configuration_files/ros1_backpack_2d_imu_odom.lua`
- `.../configuration_files/ros1_backpack_2d_localization_imu.lua`
- `src/slam/cartographer_ros/cartographer_ros/launch/*.launch.py` —— Demo / backpack / 定位系列启动文件

---

#### 13) slam/cartographer_ros/cartographer_ros_msgs（ament_cmake）

**核心职责**

- Cartographer 自定义消息与服务（轨迹、子图、传感器数据等）。

**核心文件**

- `src/slam/cartographer_ros/cartographer_ros_msgs/msg/*.msg`
- `src/slam/cartographer_ros/cartographer_ros_msgs/srv/*.srv`

---

#### 14) slam/cartographer_ros/cartographer_rviz（ament_cmake）

**核心职责**

- Cartographer 的 RViz 可视化插件（子图、轨迹、约束显示）。

**核心文件**

- `src/slam/cartographer_ros/cartographer_rviz/`

---

### 2.4 App / Web 与可视化辅助层

#### 15) yahboom_app_save_map（ament_python）— App 远程保存地图服务

**核心职责**

- 提供 `yahboomAppSaveMap` 服务：接收地图名 → 写入 SQLite(`xgo.db`) → 调用 `nav2_map_server/map_saver_cli` 保存地图文件。
- 附带一个命令行测试客户端。

**核心源文件**

- `src/yahboom_app_save_map/yahboom_app_save_map/yahboom_app_save_map.py` —— 服务端（可执行名 `server`）
- `src/yahboom_app_save_map/yahboom_app_save_map/yahboom_app_save_map_client.py` —— 测试客户端（`client`）
- `src/yahboom_app_save_map/launch/yahboom_app_save_map.launch.py`
- `src/yahboom_app_save_map/data/xgo.db` —— 地图元数据 SQLite 库

**注意**

- 地图保存路径硬编码为 `/home/yahboom/yahboomcar_ws/src/yahboomcar_nav/maps/`。
- 客户端代码中服务名写的是 `add_three_ints`，与服务端的 `yahboomAppSaveMap` 不一致（客户端未同步，服务端为实际接口）。

---

#### 16) yahboom_web_savmap_interfaces（ament_cmake）— 保存地图服务接口

**核心职责**

- 定义 `WebSaveMap` 服务类型。

**核心文件**

- `src/yahboom_web_savmap_interfaces/src/srv/WebSaveMap.srv`

```
string mapname
---
string response
```

---

#### 17) laserscan_to_point_publisher（ament_python）— 雷达点转 Path

**核心职责**

- 将 `/scan` 转换成 `nav_msgs/Path` 发布到 `/scan_points`，供 App/Web 前端绘制雷达点。
- 注意：内部节点名声明为 `robot_pose_publisher`（命名复用），且默认做了 +135° 的固定角度补偿。

**核心源文件**

- `src/laserscan_to_point_publisher/laserscan_to_point_publisher/laserscan_to_point_publish.py`

---

#### 18) robot_pose_publisher_ros2（ament_cmake）— 机器人位姿发布

**核心职责**

- 根据 TF `map → base_link` 计算位姿并发布 `/robot_pose`（`Pose` 或 `PoseStamped`）。

**核心源文件**

- `src/robot_pose_publisher_ros2/src/robot_pose_publisher.cpp`
- `src/robot_pose_publisher_ros2/launch/robot_pose_publisher_launch.py`

**参数**：`map_frame`（默认 `map`）、`base_frame`（默认 `base_link`）、`is_stamped`（默认 `false`），50 ms 定时器。

---

### 2.5 ESP32 摄像头 / AI 视觉层

#### 19) yahboom_esp32_camera（ament_python）— ESP32 摄像头桥接

**核心职责**

- 订阅 ESP32 摄像头压缩图像 `/espRos/esp32camera`，转成普通 `Image` 发布 `/esp32_img`，同时兼容 `/usb_cam/image_raw/compressed`。
- 附带标定与巡逻脚本。

**核心源文件**

- `src/yahboom_esp32_camera/yahboom_esp32_camera/sub_img.py` —— 图像桥接（可执行名 `sub_img`）
- `.../calibrate_linear.py`、`.../calibrate_angular.py`、`.../patrol.py`
- `.../transform_utils.py`、`.../test.py`、`.../untitled.py`（调试脚本）
- `src/yahboom_esp32_camera/launch/yahboom_esp32_camera_launch.py` —— IMU + EKF + 模型（`robot_type = x3`）
- `src/yahboom_esp32_camera/param/imu_filter_param.yaml`
- `src/yahboom_esp32_camera/rviz/yahboomcar.rviz`

---

#### 20) yahboom_esp32_mediapipe（ament_python）— MediaPipe 教学 Demo

**核心职责**

- MediaPipe 手势/姿态/人脸/虚拟画笔等示例与手势控车。
- 12 个可执行程序，主要用于教学演示，非整车运行必需。

**核心源文件**

- `src/yahboom_esp32_mediapipe/yahboom_esp32_mediapipe/01_HandDetector.py`
- `.../02_PoseDetector.py`
- `.../03_Holistic.py`
- `.../04_FaceMesh.py`
- `.../05_FaceEyeDetection.py`
- `.../06_FaceLandmarks.py`
- `.../07_FaceDetection.py`
- `.../08_Objectron.py`
- `.../09_VirtualPaint.py`
- `.../10_HandCtrl.py` —— 手势控制小车
- `.../11_GestureRecognition.py`
- `.../control_servo.py` —— 舵机控制

---

#### 21) yahboom_esp32ai_car（ament_python）— OpenCV / MediaPipe 视觉追踪

**核心职责**

- 视觉跟随/追踪节点：颜色追踪、人脸跟随、循线、二维码、姿态跟随、手势控制，直接发布 `/cmd_vel`。
- 也包含 OpenCV 教学脚本（`scripts/opencv/`）。

**核心源文件**

- `src/yahboom_esp32ai_car/yahboom_esp32ai_car/colorTracker.py` —— 颜色追踪（使用 `yahboomcar_msgs/Position`）
- `.../face_fllow.py` —— 人脸跟随（发布 `/cmd_vel`）
- `.../follow_line.py` —— 循线
- `.../qrTracker.py` —— 二维码追踪
- `.../pose_fllow.py` —— 姿态跟随
- `.../mono_Tracker.py`、`mono_Tracker2.py` —— 单目追踪
- `.../HandCtrl.py`、`FingerCtrl.py`、`RobotCtrl.py`、`control_shape.py`
- `.../astra_common.py`、`follow_common.py`、`media_library.py` —— 公共工具
- `.../colorHSV.text` —— HSV 阈值表
- `.../haarcascade_frontalface_default.xml` —— 人脸检测模型
- `scripts/opencv/*.py` —— OpenCV 教学示例

---

## 三、整车启动主入口与核心节点

### 3.1 主入口认定

**整车（底盘层）主入口：**

```
src/yahboomcar_bringup/launch/yahboomcar_bringup_launch.py
```

判断依据：

1. 该 Launch 覆盖了整车运行所需的最小完整链路：IMU → EKF → 里程计 TF → 模型 → 底盘速度。
2. 同包另外两个 Launch 是其变体（odomfuse / rf2o）。
3. `yahboomcar_nav/launch/navigation_bringup_launch.py` 内容与其几乎相同（仅 `mode` 默认值与 IMU 安装高度参数不同），属于导航场景的复刻版本。

启动后控制台会打印：`---------------------robot_type = stm32v2---------------------`

### 3.2 主入口拉起的核心节点

| # | 节点 / 动作 | 来源包 | 作用 | 关键参数 / 话题 |
|---|---|---|---|---|
| 1 | `complementary_filter` | imu_complementary_filter（**外部依赖**） | IMU 姿态解算 | 输出 `/imu/data` |
| 2 | `robot_state_publisher` | yahboomcar_description | 按 URDF 发布关节 TF | URDF：`STM32-V2-V1.SLDASM.urdf` |
| 3 | `joint_state_publisher` | yahboomcar_description | 发布关节状态 | — |
| 4 | `static_transform_publisher` | tf2_ros | `base_footprint → base_link` | z = 0.0335 |
| 5 | `static_transform_publisher` | tf2_ros | `base_link → imu_frame` | x=0, y=0.016325, z=0.080691 |
| 6 | `static_transform_publisher` | tf2_ros | `base_link → laser_frame` | z = 0.138 |
| 7 | **`odom_to_base_footprint`**（可执行 `base_node`） | **yahboomcar_bringup** | 订阅 `/odom_raw`，广播 `odom → base_footprint` TF | 队列深度 50 |
| 8 | **`cmd_vel_scaler`**（可执行 `cmdvel2bl`） | **yahboomcar_bringup** | `/cmd_vel` 按 `mode` 缩放为 `/cmd_vel_bl` | 默认 45 / 200 |
| 9 | **`ekf_filter_node`** | **robot_localization** | 融合 `/odom_raw` + `/imu/data` | 参数 `ekf3.yaml`；输出重映射 `/odometry/filtered → /odom` |

**注意**

- `rf2o_laser_odometry_launch` 在 `yahboomcar_bringup_launch.py` 中被 include 但**已被注释掉**，默认不启动。
- `mode` 默认值为 `default`（导航入口为 `nav`）。
- `ekf_params_file` 默认指向 `robot_localization/params/ekf3.yaml`。

### 3.3 底层数据流

```
ESP32 下位机（Micro-ROS 固件，不在本工作空间）
   ├─ 发布 /odom_raw, /scan, /imu/data_raw
   └─ 订阅 /cmd_vel_bl

/cmd_vel ──── cmdvel2bl ───────► /cmd_vel_bl
/imu/data_raw ── complementary_filter ──► /imu/data ─┐
/odom_raw ── base_node ──► TF: odom → base_footprint │
          └──────────────► ekf_filter_node ◄────────┘
                                └─► /odometry/filtered → /odom + TF
```

### 3.4 上层应用入口

| 场景 | 入口 Launch / XML | 拉起内容 |
|---|---|---|
| **App 建图** | `src/yahboomcar_nav/launch/map_cartographer_app_launch.xml` | `rosbridge_websocket`、`laserscan_to_point_publisher`、`map_cartographer_launch.py`（`cartographer_node` + `cartographer_occupancy_grid_node` + rviz + `base_link→laser_frame` 静态 TF，配置 `lds_2d.lua`）、`robot_pose_publisher`、`yahboom_app_save_map` 的 `server` |
| **App 导航** | `src/yahboomcar_nav/launch/navigation_dwb_app_launch.xml` | `rosbridge_websocket`、`laserscan_to_point_publisher`、`navigation_dwb_launch.py`（Nav2 `bringup_launch.py`：`map_server`、`amcl`、`planner_server`、`controller_server`(DWB)、`bt_navigator`、`velocity_smoother` 等 + `stop_car` + 静态 TF `base_link→laser_frame`）、`robot_pose_publisher` |
| **纯建图（RViz）** | `src/yahboomcar_nav/launch/map_cartographer_launch.py`<br>`.../map_gmapping_launch.py`<br>`.../map_slamtoolbox_launch.py` | Cartographer / Gmapping / SLAM Toolbox |
| **纯定位** | `src/yahboomcar_nav/launch/localization_imu_odom.launch.py`<br>`.../localization_imu_odom_without.launch.py` | `cartographer_node`（加载 `yahboom_map.pbstream`）+ `cartographer_occupancy_grid_node` + 静态 TF + 可选 RViz |
| **Cartographer + Nav2** | `src/yahboomcar_nav/launch/navigation_cartodwb_launch.py` | `cartographer_bringup_launch.py` + Nav2 导航 |
| **多机** | `src/yahboomcar_multi/launch/yahboomcar_bringup_multi.launch.xml`<br>`.../navigation_bringup_multi.launch.xml` | 命名空间下的 `cmdvel2bl`、`imu_filter_madgwick_node`、`ekf_node`、静态 TF、机器人模型 |
| **遥控** | `src/yahboomcar_ctrl/launch/yahboomcar_joy_launch.py` | `joy_node` + `yahboom_joy` |

---

## 四、工程注意事项与风险点

1. **下位机节点不在本工作空间**
   `/odom_raw`、`/scan`、`/imu/data_raw`、`/cmd_vel_bl` 的实际收发方为 ESP32 Micro-ROS 固件；本工作空间只负责上层算法、TF 与导航。

2. **硬编码绝对路径**
   - `src/yahboomcar_nav/launch/navigation_dwb_launch.py:20` 的默认地图路径为 `/home/yahboom/yahboomcar_ws/src/yahboomcar_nav/maps/yahboom_map.yaml`
   - `src/yahboomcar_nav/launch/localization_imu_odom.launch.py`、`..._without.launch.py` 的 pbstream 路径同样硬编码
   - `src/yahboom_app_save_map/yahboom_app_save_map/yahboom_app_save_map.py` 硬编码地图目录与 `xgo.db` 路径
   - 迁移到新机器时必须通过参数覆盖或改代码。

3. **外部依赖未随源码提供**
   需额外安装：`nav2_bringup`、`imu_complementary_filter`、`imu_filter_madgwick`、`slam_gmapping`、`slam_toolbox`、`joy`、`rosbridge_server`、`nav2_map_server`、`cartographer_ros` 等。

4. **死代码 / 不一致**
   - `yahboomcar_base_node` 的 `base_node_X3` 无 launch 引用。
   - `yahboom_app_save_map_client.py` 连接的服务名 `add_three_ints` 与服务端 `yahboomAppSaveMap` 不一致。
   - `laserscan_to_point_publisher` 内部节点名误写为 `robot_pose_publisher`；`main()` 中引用了不存在的 `robot_pose_publisher` 变量，节点退出路径会抛 `NameError`。
   - `yahboom_esp32_mediapipe` 的 setup.py 入口与文件名（数字前缀）在实际安装时可能因模块名规则报错。

5. **强制停车逻辑**
   `stop_car.py`、`laser_*.py`、`calibrate_*.py`、`patrol.py` 等在退出时通过 `os.system("ros2 topic pub --once /cmd_vel_bl ...")` 发布零速。说明下位机固件在收不到指令时不会自动停车，这是工程的安全兜底设计，但也意味着这些节点强依赖 shell 环境中的 ROS 2 命令可用。

6. **TF 树的一致性依赖人工配置**
   静态 TF（`base_link→imu_frame`、`base_link→laser_frame`）在多个 Launch 中重复定义且数值不一致（如 z 分别出现 `0.080691`、`-0.02`、`0.031701`、`0.094079`），不同入口混用时可能出现 TF 冲突或位姿偏差。

7. **话题命名风格不统一**
   部分节点使用 `/cmd_vel_bl` 绝对话题，部分使用相对话题 `cmd_vel_bl`；在多机命名空间下需特别注意 remap。

---

## 五、结论摘要

- **核心运行链路**：`yahboomcar_bringup_launch.py`（底盘）→ Nav2 / Cartographer（导航/建图）→ App/Web（rosbridge + 可视化）。
- **关键算法包**：`robot_localization`（EKF）、`cartographer_ros`（SLAM）、`rf2o_laser_odometry`（激光里程计）、`yahboomcar_laser`（反应式避障）。
- **应用层包**：`yahboomcar_nav` 是导航/建图应用的编排中心；`yahboomcar_multi` 提供多机扩展；`yahboom_esp32_*` 系列提供摄像头与 AI 视觉能力。
- **实际部署载体**：运行于 `/home/yahboom/yahboomcar_ws`，依赖大量系统级 ROS 2 包，迁移时重点关注硬编码路径与外部依赖。
