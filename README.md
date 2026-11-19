# C305 阿克曼小车 ROS 2 仿真系统

本项目基于 **Ubuntu 22.04、ROS 2 Humble 和 Gazebo Classic 11**，用于在 Gazebo 中验证 C305 四轮阿克曼小车的底盘控制、传感器、建图、定位、规划、路径跟踪和导航功能。

项目遵循以下边界：

- `auto_driving` 是真实小车算法源码，只编译和调用，不为仿真修改其源码。
- Gazebo 模型、仿真传感器、地图、参数、接口转换和统一启动入口都放在 `car_simulation`。
- 仿真模式不启动真实雷达、真实相机、串口 IMU、CAN 等硬件驱动。
- 手动控制、路径跟踪和 Nav2 同一时间只允许一个控制源。

## 1. 当前功能

| 模块 | 当前能力 | 主要接口 |
|---|---|---|
| 车辆模型 | 四轮车辆、前轮阿克曼转向、后轮驱动 | URDF/Xacro、Gazebo |
| 底盘控制 | 标准 `Twist` 转阿克曼转向和后轮差速 | `/cmd_vel` |
| 实车接口适配 | `VehicleState` 控制与反馈 | `/control_cmd`、`/vehicle_info` |
| 里程计 | Gazebo 底盘里程计和 TF | `/odom`、`odom -> base_link` |
| 激光雷达 | 3D 点云和 2D 扫描 | `/rslidar_points`、`/scan` |
| 相机 | 前、后、左、右四路图像 | `/camera_*/image_raw` |
| IMU | 原始数据和带协方差的标准输出 | `/imu/raw`、`/imu` |
| 传感器同步 | 前相机与 3D 点云近似时间同步 | `/sync/image`、`/sync/points` |
| 手动驾驶 | 键盘控制前进、后退和转向 | `teleop_twist_keyboard` |
| 自动规划 | HyaStar 基于静态地图进行单次全局规划 | `/goal_pose`、`/planning/global_path` |
| 路径跟踪 | `simple_follow_node` 跟踪规划路径 | `/planning/global_path`、`/control_cmd` |
| 激光避障 | 激光障碍检测 | `/scan`、`/obstacle_detect` |
| SLAM | `slam_toolbox` 在线建图 | `/scan`、`map -> odom` |
| 定位导航 | AMCL + Nav2，提供全局/局部代价地图 | `/map`、`/navigate_to_pose`、`/global_costmap/costmap`、`/local_costmap/costmap` |
| 目标检测 | 可选 YOLO 前相机检测 | `/camera_front/image_raw` |
| 定点巡航 | 从 YAML 读取点位，通过 Nav2 依次到达并停留 5 秒 | `/follow_waypoints` |

车辆关键参数：

| 参数 | 数值 |
|---|---:|
| 整车长度 | `1.44 m` |
| 整车宽度 | `0.88 m` |
| 轴距 | `0.82 m` |
| 轮距 | `0.75 m` |
| 最大中心转角 | `0.5 rad`，约 `28.65°` |
| 最小转弯半径 | 约 `2.11 m` |

## 2. 系统结构

```text
                         ┌──────────────────────────────┐
                         │ auto_driving 算法（只读使用） │
                         │ HyaStar / 路径跟踪 / 激光避障 │
                         └──────────────┬───────────────┘
                                        │ /control_cmd
                                        ▼
                               c305_sim_adapter
                                        │ /cmd_vel
                                        ▼
键盘 / Nav2 ── /cmd_vel ──> cmd_vel_to_ackermann
                                        │
                     ┌──────────────────┴──────────────────┐
                     ▼                                     ▼
          /ackermann_cmd_vel                  /steering_controller/commands
                     │                                     │
                     └──────────> Gazebo 车辆 <────────────┘
                                        │
                 /odom /scan /imu /camera_* /rslidar_points
```

统一启动入口：

```text
src/c305_car/launch/system_bringup.launch.py
```

### 2.1 项目目录总览

```text
car_simulation/
├── .vscode/                         # VS Code 工作区配置
├── docs/                            # 分步验证文档、巡航记录和 TF 关系图
├── maps/                            # 巡航任务使用的地图副本、点云和任务 YAML
├── scripts/                         # 环境安装、编译、巡航及系统检查脚本
├── src/                             # ROS 2 源码空间
│   ├── c305_car/                    # 车辆模型、Gazebo、Nav2、SLAM 等主体仿真包
│   ├── c305_sim_adapter/            # 实车算法接口到仿真接口的适配包
│   └── car_msg/                     # 项目自定义 ROS 2 消息包
├── build/                           # colcon 构建中间文件，自动生成
├── install/                         # 编译后的 ROS 2 安装空间，自动生成
├── log/                             # colcon 构建日志，自动生成
├── INTERFACE_CONTRACT.md             # 仿真与真实算法间的话题、消息和单位约定
├── README.md                        # 项目功能、启动、调试和故障排查说明
└── 定点巡航使用说明.md              # YAML 多点巡航的独立操作说明
```

根目录各文件夹的作用：

| 目录 | 作用 | 使用说明 |
|---|---|---|
| `.vscode/` | 保存 VS Code 对本工作区的编辑器配置 | 只影响开发环境，不参与 ROS 2 运行 |
| `docs/` | 保存分步验收文档、巡航实测记录、TF 关系图等资料 | 用于复现测试结果和定位问题 |
| `maps/` | 保存巡航脚本使用的地图、点云、预览图和 `patrol_example.yaml` | 根目录地图偏向测试与任务输入；ROS launch 默认地图位于 `src/c305_car/maps/` |
| `scripts/` | 保存项目级运维和调试脚本 | 包含 ROS 2 安装、工作区初始化、系统检查及多点巡航 |
| `src/` | ROS 2 工作区的源码目录 | 需要编译的 ROS 包都放在这里 |
| `build/` | CMake、Python 构建缓存及测试中间文件 | 由 `colcon build` 生成，不要手动修改 |
| `install/` | ROS 2 实际加载的节点、launch、配置和资源 | 由 `colcon build` 生成，每个新终端需要 `source install/setup.bash` |
| `log/` | 保存每次 colcon 编译的控制台输出和错误日志 | 编译失败时优先检查此目录 |

根目录中的 `frames_*.gv` 和 `frames_*.pdf` 是通过 TF 工具生成的调试快照，不参与编译或运行；新的验证资料建议统一放入 `docs/`。

### 2.2 `src/c305_car` 主仿真包

`c305_car` 是项目的主体资源包，负责描述车辆、启动 Gazebo、配置控制器，并组织 SLAM、AMCL、Nav2、规划和目标检测入口。

```text
src/c305_car/
├── config/                          # ros2_control、RViz、SLAM、Nav2 和规划参数
├── images/                          # 真实小车前后左右外观参考照片
├── launch/                          # 各功能的 ROS 2 launch 启动文件
├── maps/                            # 随 ROS 包安装并供定位、导航使用的地图
├── media/                           # Gazebo 自定义材质定义
├── meshes/                          # 车辆零部件 STL 网格模型
├── scripts/                         # 控制桥接及地图/世界生成工具
├── urdf/                            # 车体、关节、传感器和 ros2_control 模型
├── weights/                         # YOLO 等感知模型权重
├── worlds/                          # Gazebo 仿真场景和场景网格
├── CMakeLists.txt                   # ament_cmake 构建和资源安装规则
├── package.xml                      # ROS 2 包信息及运行依赖
└── requirements-yolo-cpu.txt        # CPU 版 YOLO Python 依赖
```

| 子目录 | 主要内容 |
|---|---|
| `config/` | `controllers.yaml` 配置底盘控制器；`nav2_c305_ackermann.yaml` 配置 Nav2/AMCL；`slam_c305.yaml` 配置建图；行为树 XML 定义阿克曼导航流程 |
| `launch/` | `system_bringup.launch.py` 是总体入口；其余文件分别负责基础 Gazebo、Nav2、模型显示和前相机 YOLO |
| `maps/` | 保存 `gazebo`、`map4`、`my_map`、`park` 等 PGM/YAML 地图；这些资源会安装到 `install/c305_car/share/c305_car/maps/` |
| `urdf/` | `c305_car.urdf.xacro` 定义车体尺寸、关节、四路相机、雷达、IMU、Gazebo 插件和控制接口 |
| `worlds/` | `map4.world` 是当前默认场景；`perception_test.world` 用于感知功能测试 |
| `scripts/` | `cmd_vel_to_ackermann.py` 将 `/cmd_vel` 转为前轮转向和后轮速度；另外两个脚本用于生成测试地图和 Gazebo 世界 |
| `media/`、`meshes/` | 保存 Gazebo 材质和车辆外观网格，供 URDF/World 引用 |
| `images/` | 保存真实车辆四个方向的参考照片，不参与节点运行，也不会由当前 CMake 规则安装到 `install/` |
| `weights/` | 保存 `yolov8n.pt`，由 `yolo_front.launch.py` 作为默认检测模型使用 |

### 2.3 适配包与消息包

`src/c305_sim_adapter/` 是仿真与真实小车算法之间的接口层，不修改 `auto_driving` 源码：

| 路径 | 作用 |
|---|---|
| `c305_sim_adapter/sim_adapter.py` | 将 `/control_cmd` 的 `VehicleState` 转为 Gazebo 使用的 `/cmd_vel`，并根据 `/odom` 发布 `/vehicle_info` |
| `c305_sim_adapter/imu_conditioner.py` | 补充仿真 IMU 的协方差等字段，发布标准化 `/imu` |
| `c305_sim_adapter/sensor_sync.py` | 对前相机图像与 3D 点云做近似时间同步 |
| `launch/sim_adapter.launch.py` | 单独启动 `sim_adapter`，用于独立验证 `VehicleState` 控制和反馈接口 |
| `setup.py`、`setup.cfg`、`resource/` | `ament_python` 包安装配置和 ROS 2 包索引资源 |

`src/car_msg/` 定义仿真和真实算法共用的消息接口：

| 路径 | 作用 |
|---|---|
| `msg/VehicleState.msg` | 车辆速度、转角、制动、挡位、灯光和电量的控制/反馈消息 |
| `msg/OrinPose.msg` | 带消息头的车辆位姿消息 |
| `CMakeLists.txt`、`package.xml` | 生成消息代码并声明 `geometry_msgs`、`std_msgs` 等依赖 |

### 2.4 项目级脚本与文档

| 路径 | 作用 |
|---|---|
| `scripts/install_ros2_humble.sh` | 安装 ROS 2 Humble、Gazebo、Nav2、SLAM 和控制相关系统依赖 |
| `scripts/setup_workspace.sh` | 执行依赖检查、`rosdep` 和工作区编译 |
| `scripts/check_simulation.sh` | 检查仿真运行中的关键节点、话题、TF 和控制器 |
| `scripts/patrol_from_yaml.py` | 读取巡航 YAML，通过 Nav2 `FollowWaypoints` 动作依次发送多个目标点 |
| `maps/patrol_example.yaml` | 多点巡航任务示例和当前测试点配置 |
| `INTERFACE_CONTRACT.md` | 记录仿真与 `auto_driving` 之间的话题、消息、坐标系和单位契约 |
| `docs/仿真小车分步验证文档.md` | 按模块记录验证命令、实测结果和已知问题 |
| `docs/巡航验证记录.md` | 记录多点巡航的实测过程与结果 |

源文件应在 `src/`、`scripts/`、`maps/` 或项目文档中修改。运行 `ros2 launch` 时加载的是 `install/` 中的安装结果，因此修改 launch、配置、地图或节点后，需要重新编译相关包并重新执行 `source install/setup.bash`。

### 2.5 与真实小车流程的对应关系

本项目按真实小车的执行顺序组织调试，但把硬件驱动替换为 Gazebo：

| 真实小车流程 | 仿真对应实现 |
|---|---|
| 启动四路 USB 相机 | Gazebo 自动发布四路 `/camera_*/image_raw` |
| 启动 Robosense 雷达驱动 | Gazebo 自动发布 `/rslidar_points` 和 `/scan` |
| 启动串口 IMU | Gazebo `/imu/raw` 经调理后发布 `/imu` |
| 配置 CAN 并启动底盘节点 | `gazebo_ros2_control` + `c305_sim_adapter` |
| 轮式里程计与 EKF | Gazebo 底盘直接发布 `/odom` 和 TF |
| 启动静态传感器 TF | URDF + `robot_state_publisher` 自动发布 |
| 雷达 SLAM 建图 | `slam_toolbox` 使用 `/scan` 在线建图 |
| PCD 转 PGM | 仿真直接通过 `map_saver_cli` 保存 PGM/YAML |
| 地图定位 | AMCL 使用栅格地图定位 |
| Nav2 规划和控制 | Nav2 输出 `/cmd_vel`，阿克曼桥执行 |

仿真中不执行 `devmem`、`modprobe mttcan`、`ip link set can0` 等真实底盘命令，也不启动 `rslidar_sdk`、`camera_driver`、`imu_node` 或 `car_cmd_interface`。

## 3. 环境安装与编译

### 3.1 系统要求

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic 11
- Python 3.10
- 已编译的真实小车算法工作区：`/home/wjg/projects/auto_driving`

### 3.2 安装 ROS 2 和依赖

首次安装可运行：

```bash
cd /home/wjg/projects/car_simulation
sudo bash scripts/install_ros2_humble.sh
```

如果 ROS 2 已安装，不需要重复运行安装脚本。

### 3.3 编译真实小车算法工作区

仿真会调用 `auto_driving` 中的 `emplanner`、`car_simple_follow`、`laser_avoid` 和可选的 `yolo_ros`。先确保所需算法包已经完成编译：

```bash
cd /home/wjg/projects/auto_driving
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  car_msg \
  car_simple_follow \
  laser_avoid \
  emplanner \
  yolo_msgs \
  yolo_ros
```

不要为了仿真修改 `auto_driving` 源码。

### 3.4 编译仿真工作区

```bash
cd /home/wjg/projects/car_simulation
source /opt/ros/humble/setup.bash
source /home/wjg/projects/auto_driving/install/setup.bash

colcon build --symlink-install
```

也可以使用项目脚本：

```bash
bash scripts/setup_workspace.sh
```

修改 launch、配置、地图或 Python 节点后，建议重新编译相关包：

```bash
colcon build --symlink-install --packages-select \
  car_msg c305_sim_adapter c305_car
```

### 3.5 每个新终端加载环境

每个运行 ROS 2 命令的终端都执行项目环境脚本：

```bash
cd /home/wjg/projects/car_simulation
source scripts/setup_ros_env.sh
```

脚本会退出当前终端的 Conda 环境，加载 ROS 2 Humble、`auto_driving` 和本项目，并设置 CycloneDDS。ROS 2 Humble 的 Python 扩展使用系统 Python 3.10，不要用 Conda 的 Python 运行 ROS 2、RViz 或 rqt。脚本加载后可以检查：

```bash
command -v python3
python3 --version
```

预期分别为 `/usr/bin/python3` 和 `Python 3.10.x`。

## 4. 快速启动

### 4.1 键盘驾驶

终端 1：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=teleop \
  localization_mode:=none \
  gui:=true \
  rviz:=false \
  use_sensor_sync:=false
```

终端 2：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel
```

常用按键：

| 按键 | 动作 |
|---|---|
| `i` / `,` | 前进 / 后退 |
| `u` / `o` | 左前 / 右前 |
| `m` / `.` | 左后 / 右后 |
| `k` | 停车 |
| `q` / `z` | 同时提高 / 降低速度和转向量 |
| `w` / `x` | 只调整线速度 |
| `e` / `c` | 只调整转向量 |

`j` 和 `l` 是原地旋转命令，阿克曼小车不能原地旋转，因此车身不会移动。驾驶时按住或连续按移动键，控制器在指令超时后会自动停车。

### 4.2 路径规划与跟踪

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=path_tracking \
  localization_mode:=none \
  gui:=true \
  rviz:=true \
  use_em_planner:=true \
  use_avoidance:=true
```

在 RViz 使用 `2D Goal Pose` 设置目标，也可从终端发布：

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
"{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}"
```

控制链路：

```text
/goal_pose
 -> hya_star_node
 -> /planning/global_path
 -> simple_follow_node
 -> /control_cmd
 -> c305_sim_adapter
 -> /cmd_vel
 -> Gazebo
```

### 4.3 SLAM 建图

启动 SLAM，同时使用键盘驾驶探索环境：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=teleop \
  localization_mode:=slam \
  gui:=true \
  rviz:=true \
  use_sensor_sync:=false
```

另开终端启动键盘：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -r cmd_vel:=/cmd_vel
```

当前项目的 RViz 配置主要用于车辆、激光和 TF 调试。建图时在 RViz 中：

1. 将 **Global Options → Fixed Frame** 改为 `map`。
2. 点击 **Add → By display type → Map**，话题选择 `/map`。
3. 保留 `LaserScan=/scan` 和 `TF`，边移动边检查地图是否漂移、错位以及能否形成回环。

建图过程应低速、平稳，尽量从不同方向重复经过已有区域形成回环。保存前检查 `/map` 正在持续更新：

```bash
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map base_link
```

车辆行驶并完成环境覆盖后保存地图：

```bash
mkdir -p /home/wjg/projects/car_simulation/src/c305_car/maps/my_map

ros2 run nav2_map_server map_saver_cli \
  -f /home/wjg/projects/car_simulation/src/c305_car/maps/my_map/c305_map \
  --ros-args \
  -p use_sim_time:=true \
  -p save_map_timeout:=10.0
```

正常会生成：

```text
c305_map.yaml
c305_map.pgm
```

地图保存到源码目录后需要重新编译 `c305_car`，安装空间才能包含新地图：

```bash
cd /home/wjg/projects/car_simulation
colcon build --symlink-install --packages-select c305_car
source install/setup.bash
```

### 4.4 AMCL 定位与 Nav2 导航

使用项目默认 Gazebo 地图：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=nav2 \
  localization_mode:=amcl \
  gui:=true \
  rviz:=true \
  use_sensor_sync:=false
```

使用刚保存的地图：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=nav2 \
  localization_mode:=amcl \
  map_file:=/home/wjg/projects/car_simulation/src/c305_car/maps/my_map/c305_map.yaml \
  gui:=true \
  rviz:=true \
  use_sensor_sync:=false
```

总体启动中的 `rviz:=true` 使用车辆调试配置。若要用完整的 Nav2 面板、代价地图显示、**2D Pose Estimate** 和 **Nav2 Goal**，再开一个终端启动 Nav2 默认 RViz：

```bash
ros2 run rviz2 rviz2 \
  -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz \
  --ros-args -p use_sim_time:=true
```

如果初始位姿不是地图原点，先使用 **2D Pose Estimate** 设置初始位置和朝向，等待激光扫描与地图基本重合后，再使用 **Nav2 Goal** 发送目标。

也可以通过命令行发送目标：

```bash
ros2 action send_goal /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}" \
  --feedback
```

导航要求：

- 地图与 Gazebo 世界中的障碍物位置一致。
- `/scan`、`/odom` 和 TF 持续更新。
- TF 链为 `map -> odom -> base_link -> lidar`。
- `control_mode:=nav2` 必须与 `localization_mode:=amcl` 配合。
- 不要同时启动键盘节点或路径跟踪节点。

### 4.5 YAML 定点巡航

定点巡航使用 AMCL + Nav2 的 `FollowWaypoints` 动作。先按 4.4 节启动 Nav2，在 RViz 设置初始位姿并确认单目标导航可用。编辑 `maps/patrol_example.yaml`，使用地图坐标米和朝向角度：

```yaml
frame_id: map
waypoints:
  - {x: 1.0, y: 0.0, yaw_deg: 0.0}
  - {x: 2.0, y: 0.0, yaw_deg: 0.0}
```

在另一个已加载统一环境的终端先预览点位，再执行一轮：

```bash
python3 scripts/patrol_from_yaml.py maps/patrol_example.yaml --dry-run
python3 scripts/patrol_from_yaml.py maps/patrol_example.yaml
```

每点到达后等待 5 秒仿真时间。巡航过程中不要再发送 Nav2 Goal、键盘控制或另一个巡航任务。任一点失败时本轮停止，不会跳过失败点。重复运行可用 `--rounds 2`。取消时按 `Ctrl+C`，脚本会尝试取消正在执行的目标。

`maps/patrol_example.yaml` 中的示例坐标属于当前测试地图，不保证适用于改过的地图或初始位置。详细坐标采集、配置方法和实测范围见[定点巡航使用说明](定点巡航使用说明.md)和[巡航验证记录](docs/巡航验证记录.md)。

## 5. 总体启动模式

统一启动命令格式：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=<控制模式> \
  localization_mode:=<定位模式> \
  gui:=true \
  rviz:=false
```

### 5.1 控制模式

| `control_mode` | 启动内容 | 用途 |
|---|---|---|
| `none` | 只启动仿真底盘，不启动上层控制算法 | 传感器和接口调试 |
| `teleop` | 关闭适配器的 `/cmd_vel` 输出，由键盘独占控制 | 手动驾驶、建图 |
| `path_tracking` | HyaStar、路径跟踪、可选激光避障 | 原算法链路验证 |
| `nav2` | Nav2 规划与控制 | 地图导航 |

`path_tracking` 和 `nav2` 是独立导航链路。`path_tracking` 下的 HyaStar 使用静态地图 `/global_map` 做单次全局规划，不启动 Nav2 的全局/局部代价地图，因此 RViz 中 Nav2 costmap 显示 `No map received` 是预期结果。该模式的 `laser_avoid` 只触发停车和恢复，不会动态修改路径或绕过临时障碍。需要 Nav2 膨胀层和 costmap 时，使用 `control_mode:=nav2 localization_mode:=amcl`。

### 5.2 定位模式

| `localization_mode` | `map -> odom` 发布者 | 用途 |
|---|---|---|
| `none` | 仿真静态 TF 节点 | 底盘、传感器、路径跟踪调试 |
| `slam` | `slam_toolbox` | 在线建图 |
| `amcl` | AMCL | 已知地图定位与导航 |

推荐组合：

| 功能 | `control_mode` | `localization_mode` |
|---|---|---|
| 基础仿真 | `none` | `none` |
| 键盘驾驶 | `teleop` | `none` |
| SLAM 建图 | `teleop` | `slam` |
| HyaStar 路径跟踪 | `path_tracking` | `none` |
| Nav2 导航 | `nav2` | `amcl` |
| YAML 多点巡航 | `nav2` | `amcl` |

### 5.3 其他常用参数

| 参数 | 默认值 | 说明 |
|---|---|---|
| `gui` | `true` | 是否显示 Gazebo 图形界面 |
| `rviz` | `false` | 是否启动 RViz |
| `use_sensor_sync` | `true` | 是否同步前相机和 3D 点云 |
| `use_em_planner` | `true` | 路径跟踪模式下是否启动 HyaStar |
| `use_avoidance` | `true` | 路径跟踪模式下是否启动激光避障 |
| `use_yolo` | `false` | 是否启动前相机 YOLO |
| `yolo_device` | `cpu` | YOLO 推理设备，如 `cpu` 或 `cuda:0` |
| `map_file` | Gazebo 默认地图 | AMCL、Nav2 和 HyaStar 使用的地图 |
| `nav2_params_file` | `nav2_c305_ackermann.yaml` | Nav2 参数文件 |
| `slam_params_file` | `slam_c305.yaml` | SLAM 参数文件 |

无图形界面运行：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=none \
  localization_mode:=none \
  gui:=false \
  rviz:=false
```

## 6. 单独启动与模块调试

统一启动适合完整功能验证；以下方法用于缩小故障范围。

### 6.1 只在 RViz 查看车辆模型

```bash
ros2 launch c305_car display_c305_car.launch.py
```

该模式不启动 Gazebo，不会产生传感器数据或里程计。

### 6.2 只启动 Gazebo、底盘和传感器

```bash
ros2 launch c305_car gazebo_c305_car.launch.py \
  gui:=true \
  rviz:=false \
  steering_bridge:=true \
  sim_adapter:=true
```

检查控制器：

```bash
ros2 control list_controllers
```

预期三个控制器均为 `active`：

```text
joint_state_broadcaster
diff_drive_controller
steering_controller
```

### 6.3 单独测试 `/cmd_vel` 底盘控制

避免 `/control_cmd` 适配器占用控制链路：

```bash
ros2 launch c305_car gazebo_c305_car.launch.py \
  sim_adapter:=false \
  steering_bridge:=true \
  gui:=true
```

另开终端持续发布前进转向指令：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}, angular: {z: 0.15}}"
```

按 `Ctrl+C` 停止发布，底盘会在命令超时后停车。

检查结果：

```bash
ros2 topic echo /odom --once
ros2 topic echo /joint_states --once
ros2 topic info /cmd_vel --verbose
```

### 6.4 单独测试阿克曼桥接节点

终端 1 启动 Gazebo并关闭桥接与适配器：

```bash
ros2 launch c305_car gazebo_c305_car.launch.py \
  steering_bridge:=false \
  sim_adapter:=false
```

终端 2 启动桥接：

```bash
ros2 run c305_car cmd_vel_to_ackermann.py
```

终端 3 发布 `/cmd_vel`，并观察输出：

```bash
ros2 topic echo /ackermann_cmd_vel
ros2 topic echo /steering_controller/commands
```

### 6.5 单独测试 `VehicleState` 底盘适配

终端 1 启动基础仿真，但关闭内置适配器：

```bash
ros2 launch c305_car gazebo_c305_car.launch.py sim_adapter:=false
```

终端 2 启动适配器：

```bash
ros2 launch c305_sim_adapter sim_adapter.launch.py
```

终端 3 发送控制命令：

```bash
ros2 topic pub -r 10 /control_cmd car_msg/msg/VehicleState \
  "{velocity: 0.3, steering: 8.0, brake: 0.0, gears: 0.0, led: auto, battary: 100.0}"
```

查看反馈：

```bash
ros2 topic echo /vehicle_info
```

接口语义：

- `velocity`：纵向速度，单位 `m/s`，正数前进、负数倒车。
- `steering`：等效前轮中心转角，单位为度，左正右负。
- `brake`：大于 `0.01` 时停车。
- `gears`：当前保留为 `0.0`，方向由速度符号表示。
- 连续 `0.5 s` 没有收到控制命令时自动停车。

### 6.6 单独检查传感器

启动基础仿真后执行：

```bash
ros2 topic hz /scan
ros2 topic hz /rslidar_points
ros2 topic hz /imu
ros2 topic hz /camera_front/image_raw
```

查看数据：

```bash
ros2 topic echo /scan --once
ros2 topic echo /imu --once
ros2 run rqt_image_view rqt_image_view
```

四路相机：

```text
/camera_front/image_raw
/camera_rear/image_raw
/camera_left/image_raw
/camera_right/image_raw
```

录制仿真传感器数据用于离线复现：

```bash
ros2 bag record \
  -o c305_debug_bag \
  /camera_front/image_raw \
  /camera_front/camera_info \
  /rslidar_points \
  /scan \
  /imu \
  /odom \
  /tf \
  /tf_static \
  /clock
```

回放时发布仿真时钟：

```bash
ros2 bag play c305_debug_bag --clock
```

### 6.7 单独测试相机与点云同步

基础仿真已经运行时：

```bash
ros2 run c305_sim_adapter sensor_sync --ros-args \
  -p image_topic:=/camera_front/image_raw \
  -p pointcloud_topic:=/rslidar_points \
  -p max_interval_sec:=0.2
```

检查同步输出：

```bash
ros2 topic hz /sync/image
ros2 topic hz /sync/points
```

如果使用统一启动，设置 `use_sensor_sync:=true` 即可自动启动该节点。

### 6.8 单独测试路径跟踪器

关闭 HyaStar 和避障，只启动 `simple_follow_node`：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=path_tracking \
  localization_mode:=none \
  use_em_planner:=false \
  use_avoidance:=false \
  gui:=true \
  rviz:=true
```

手动发送测试路径：

```bash
ros2 topic pub --once /planning/global_path nav_msgs/msg/Path \
"{header: {frame_id: map}, poses: [
  {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}},
  {header: {frame_id: map}, pose: {position: {x: 0.5, y: 0.0}, orientation: {w: 1.0}}},
  {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}
]}"
```

检查路径和控制输出：

```bash
ros2 topic echo /planning/global_path --once
ros2 topic hz /control_cmd
ros2 topic echo /vehicle_info
```

### 6.9 单独测试 SLAM

启动基础仿真时关闭默认 `map -> odom` 静态 TF：

```bash
ros2 launch c305_car gazebo_c305_car.launch.py \
  publish_map_to_odom:=false \
  sim_adapter_command_bridge:=false
```

另开终端启动 SLAM：

```bash
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=true \
  slam_params_file:=/home/wjg/projects/car_simulation/install/c305_car/share/c305_car/config/slam_c305.yaml
```

随后启动键盘节点控制车辆。单独调试时必须保证没有其他节点发布 `map -> odom`。

### 6.10 单独测试 AMCL 与 Nav2

推荐先使用总体启动验证，因为总体启动会自动处理地图、生命周期节点、参数重写和 TF 发布权：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=nav2 \
  localization_mode:=amcl \
  gui:=true \
  rviz:=true
```

定位节点检查：

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 topic echo /amcl_pose --once
```

Nav2 检查：

```bash
ros2 action list | grep navigate
ros2 topic echo /plan --once
ros2 topic echo /cmd_vel
```

## 7. YOLO 前相机检测

YOLO 是可选功能。先安装独立 Python 环境：

```bash
sudo apt install -y python3-pip python3.10-venv
python3 -m venv /home/wjg/.local/yolo_ros

/home/wjg/.local/yolo_ros/bin/pip install --upgrade pip
/home/wjg/.local/yolo_ros/bin/pip install \
  -r /home/wjg/projects/car_simulation/src/c305_car/requirements-yolo-cpu.txt
```

验证依赖时使用虚拟环境自己的解释器：

```bash
"$HOME/.local/yolo_ros/bin/python" -c \
  'import torch, ultralytics; print(torch.__version__, ultralytics.__version__)'
```

ROS 2 本身仍使用系统 Python 3.10。`yolo_front.launch.py` 会将独立环境的 site-packages 加入 YOLO 节点的 `PYTHONPATH`，不要在 Conda Python 或系统 Python 中安装这组推理依赖。

单独启动检测节点：

```bash
ros2 launch c305_car yolo_front.launch.py \
  input_image_topic:=/camera_front/image_raw \
  input_camera_info_topic:=/camera_front/camera_info \
  device:=cpu
```

随总体系统启动：

```bash
ros2 launch c305_car system_bringup.launch.py \
  control_mode:=none \
  localization_mode:=none \
  use_yolo:=true \
  yolo_device:=cpu
```

当前 `yolo_front.launch.py` 只启动检测节点，默认命名空间为 `/yolo_front`，主要输出为：

```text
/yolo_front/detections
```

检查检测结果：

```bash
ros2 topic info /yolo_front/detections -v --no-daemon --spin-time 3
ros2 topic echo /yolo_front/detections yolo_msgs/msg/DetectionArray \
  --no-daemon --spin-time 3
```

图像查看：

```bash
ros2 run rqt_image_view rqt_image_view
```

在 rqt 下拉框选择 `/camera_front/image_raw`。若列表为空，刷新话题列表并确认 Gazebo 正在发布图像：

```bash
ros2 topic info /camera_front/image_raw -v --no-daemon --spin-time 3
ros2 topic hz /camera_front/image_raw
```

实际识别测试时，把清晰可见的行人或汽车放到相机视野内，观察 detection 数组中的 `class_name`、`score` 和 `bbox`。空场景返回空数组 `[]` 属于正常结果。项目含 `src/c305_car/models/yolo_test_person/model.sdf` 作为 Gazebo 本地静态人形网格模型。模型可以通过 `/spawn_entity` 生成，但是否会被 YOLO 识别取决于网格外观和相机画面；普通几何方箱不保证能被分类为行人。

在车头前方约 1.5 m 生成测试行人：

```bash
ros2 run gazebo_ros spawn_entity.py \
  -entity yolo_test_person \
  -x 1.5 -y 0 -z 0 -Y 3.14159 \
  -file /home/wjg/projects/car_simulation/src/c305_car/models/yolo_test_person/model.sdf
```

确认实体位置并在 Gazebo 画面中检查它是否处于相机视野：

```bash
gz model -m yolo_test_person -p
```

测试后移除实体：

```bash
gz model -m yolo_test_person -d
```

启动检测时不需要重启已运行的 Gazebo：

```bash
ros2 launch c305_car yolo_front.launch.py \
  input_image_topic:=/camera_front/image_raw \
  input_camera_info_topic:=/camera_front/camera_info \
  device:=cpu use_sim_time:=true
```

真实小车文档中的 `dbg_image`、边界框 Marker 和 tracking 由额外的调试或跟踪节点产生，不属于当前 `yolo_front.launch.py` 的默认启动内容。

如果 Python 包安装在其他目录，通过 `YOLO_PYTHONPATH` 指定：

```bash
export YOLO_PYTHONPATH=/path/to/python3.10/site-packages
```

## 8. 主要话题和坐标系

### 8.1 控制与状态

| 话题 | 类型 | 说明 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 标准车体速度指令 |
| `/control_cmd` | `car_msg/msg/VehicleState` | 路径跟踪算法控制指令 |
| `/vehicle_info` | `car_msg/msg/VehicleState` | 仿真实际车速、转角和制动反馈 |
| `/vehicle_state` | `car_msg/msg/VehicleState` | 兼容状态反馈 |
| `/ackermann_cmd_vel` | `geometry_msgs/msg/Twist` | 送入后轮控制器的内部指令 |
| `/steering_controller/commands` | `std_msgs/msg/Float64MultiArray` | 左右前轮转角 |
| `/odom` | `nav_msgs/msg/Odometry` | 里程计 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 车轮和转向关节状态 |

### 8.2 传感器

| 话题 | 类型 | 坐标系 |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | `lidar` |
| `/rslidar_points` | `sensor_msgs/msg/PointCloud2` | `rslidar` |
| `/imu/raw` | `sensor_msgs/msg/Imu` | `imu_link` |
| `/imu` | `sensor_msgs/msg/Imu` | `imu_link` |
| `/camera_front/image_raw` | `sensor_msgs/msg/Image` | `camera_front_optical_frame` |
| `/camera_rear/image_raw` | `sensor_msgs/msg/Image` | `camera_rear_optical_frame` |
| `/camera_left/image_raw` | `sensor_msgs/msg/Image` | `camera_left_optical_frame` |
| `/camera_right/image_raw` | `sensor_msgs/msg/Image` | `camera_right_optical_frame` |
| `/sync/image` | `sensor_msgs/msg/Image` | 保留输入图像坐标系 |
| `/sync/points` | `sensor_msgs/msg/PointCloud2` | 保留输入点云坐标系 |

### 8.3 TF 发布权

```text
map -> odom -> base_link -> 车辆部件和传感器
```

| 模式 | `map -> odom` 发布者 |
|---|---|
| `localization_mode:=none` | `sim_map_to_odom` 静态节点 |
| `localization_mode:=slam` | `slam_toolbox` |
| `localization_mode:=amcl` | `amcl` |

同一个 TF 只能有一个发布者。统一启动文件会自动切换；手动拆分节点时需要自行关闭静态 TF。

## 9. 调试和验收命令

### 9.1 检查节点

```bash
ros2 node list | sort
```

基础仿真应包含：

```text
/controller_manager
/robot_state_publisher
/cmd_vel_to_ackermann
/c305_sim_adapter
/imu_conditioner
```

### 9.2 检查话题连接

```bash
ros2 topic info /cmd_vel --verbose
ros2 topic info /control_cmd --verbose
ros2 topic info /vehicle_info --verbose
ros2 topic info /scan --verbose
```

在 `teleop` 模式下，启动键盘节点前 `/cmd_vel` 应没有发布者；启动后发布者应为键盘节点。

在 `path_tracking` 模式下：

- `/control_cmd` 发布端应包含 `simple_follow_node`。
- `/control_cmd` 订阅端应包含 `c305_sim_adapter`。
- `/cmd_vel` 发布端应包含 `c305_sim_adapter`。

### 9.3 检查 TF

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo base_link lidar
ros2 run tf2_tools view_frames
```

也可以实时查看 TF 树：

```bash
ros2 run rqt_tf_tree rqt_tf_tree
```

### 9.4 检查系统频率

```bash
ros2 topic hz /odom
ros2 topic hz /scan
ros2 topic hz /rslidar_points
ros2 topic hz /imu
ros2 topic hz /camera_front/image_raw
```

Gazebo 实际频率会受计算机性能和实时因子影响。调试重点是数据持续发布、时间戳递增、类型正确且 TF 连通。

### 9.5 检查 Nav2 生命周期

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
```

正常导航时这些节点应处于 `active` 状态。

## 10. 常见问题

### 10.1 `ros2：未找到命令`

当前终端没有加载 ROS 2：

```bash
source /opt/ros/humble/setup.bash
```

### 10.2 `Package 'c305_car' not found`

工作区未编译或当前终端未加载：

```bash
cd /home/wjg/projects/car_simulation
source /opt/ros/humble/setup.bash
source /home/wjg/projects/auto_driving/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 10.3 `Package 'orin_launch' not found`

仿真统一入口已经放在 `c305_car`，使用：

```bash
ros2 launch c305_car system_bringup.launch.py
```

### 10.4 键盘控制不了小车

确认使用：

```text
control_mode:=teleop
```

不要在 `path_tracking` 或 `nav2` 模式下同时运行键盘节点。检查控制权：

```bash
ros2 topic info /cmd_vel --verbose
```

键盘终端必须保持为当前活动窗口。`j`、`l` 是原地旋转，对阿克曼车无效；使用 `u`、`i`、`o`、`m`、`,`、`.`。

### 10.5 小车只能短暂移动

底盘带有约 `0.5 s` 的指令超时。使用键盘时按住或连续按键；手动发布时使用 `-r 10` 持续发送：

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.3}, angular: {z: 0.0}}"
```

### 10.6 Gazebo 启动失败或端口被占用

先正常关闭旧启动终端。确认没有残留进程：

```bash
pgrep -af 'gzserver|gzclient|ros2 launch'
```

必要时只结束确认属于本项目的残留进程，然后重新启动。

### 10.7 SLAM 或 AMCL 出现 TF 冲突

通常是两个节点同时发布 `map -> odom`。使用统一启动入口，并选择正确的 `localization_mode`。手动启动 SLAM 或 AMCL 时，需要设置：

```text
publish_map_to_odom:=false
```

### 10.8 Nav2 接收目标后不移动

依次检查：

```bash
ros2 topic echo /amcl_pose --once
ros2 action list | grep navigate
ros2 topic echo /plan --once
ros2 topic echo /cmd_vel
ros2 run tf2_ros tf2_echo map base_link
```

同时确认目标点位于地图空闲区域，初始位姿正确，并且没有键盘或路径跟踪节点占用 `/cmd_vel`。

### 10.9 相机没有图像

检查图像话题和 Gazebo 日志：

```bash
ros2 topic list | grep camera
ros2 topic hz /camera_front/image_raw
```

虚拟机图形性能不足时，相机频率会降低。无显示环境下使用相机功能时，还需要保证 Gazebo 渲染环境可用。

### 10.10 修改了配置但运行结果没有变化

重新编译并重新加载工作区：

```bash
cd /home/wjg/projects/car_simulation
colcon build --symlink-install --packages-select c305_car c305_sim_adapter
source install/setup.bash
```

然后关闭旧的 launch 进程再重新启动。

## 11. 当前限制

- Gazebo Classic 已经停止上游维护，但本项目当前仍基于 Gazebo Classic 11。
- GNSS 天线目前只有模型，没有 GNSS 传感器数据插件。
- 相机使用大视场角模拟广角效果，不包含真实鱼眼畸变模型。
- YOLO CPU 依赖清单和本地权重已具备，实际识别效果取决于目标模型、相机视野和光照，部署到 GPU 还需匹配 CUDA/PyTorch 版本。
- 仿真传感器频率与 Gazebo 实时因子相关，虚拟机负载高时会降低。
- `auto_driving` 中算法行为由其实车源码决定，仿真侧只通过参数、话题和接口适配。

## 12. 相关文件

| 文件 | 用途 |
|---|---|
| `src/c305_car/launch/system_bringup.launch.py` | 总体启动入口 |
| `src/c305_car/launch/gazebo_c305_car.launch.py` | 基础 Gazebo 仿真 |
| `src/c305_car/config/controllers.yaml` | ros2_control 控制器参数 |
| `src/c305_car/config/slam_c305.yaml` | SLAM 参数 |
| `src/c305_car/config/nav2_c305_ackermann.yaml` | Nav2 与 AMCL 参数 |
| `src/c305_car/config/emplanner_c305.yaml` | HyaStar 仿真参数 |
| `src/c305_car/maps/gazebo/gazebo_world.yaml` | 默认 Gazebo 导航地图 |
| `src/c305_car/scripts/cmd_vel_to_ackermann.py` | Twist 到阿克曼控制转换 |
| `src/c305_sim_adapter/c305_sim_adapter/sim_adapter.py` | 实车控制接口与仿真底盘适配 |
| `src/c305_sim_adapter/c305_sim_adapter/sensor_sync.py` | 相机与点云时间同步 |
| `docs/仿真小车分步验证文档.md` | 当前环境下的分步验收命令、实测值和已知问题 |
| `仿真小车两周工作总结.md` | 功能验证结果和适配记录 |
