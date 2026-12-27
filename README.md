# JetRover — UGV 上位机 ROS 2 工作区

Jetson Orin Nano Super，Ubuntu 22.04，ROS 2 Humble。当前 UGV Rover 使用 ESP32 底盘、LD06 和车体前方固定安装的 OAK-D Lite。底盘通过 230400 baud UART 交换逐行 JSON。主仓库固定四个 Git 子模块的提交。

## 克隆与构建

```bash
git clone --recurse-submodules https://github.com/Yangyongyu0506/JetRover.git UGV_Rover
cd UGV_Rover
# 已有克隆更新后也要同步子模块
git submodule sync --recursive
git submodule update --init --recursive
git submodule status
```

在已安装 ROS 2 Humble、colcon 和 C++ 编译工具的 Jetson 上准备依赖。首次部署的相机脚本会安装系统 DepthAI ROS 驱动并写入 USB 权限规则。确保用户属于 plugdev 和 dialout 组。

```bash
sudo bash ros2_ws/src/ugv_oak/scripts/setup_device.sh
sudo apt install libceres-dev libeigen3-dev libboost-all-dev libopencv-dev nlohmann-json3-dev     ros-humble-cv-bridge ros-humble-tf2-geometry-msgs ros-humble-robot-state-publisher     ros-humble-rosbag2 ros-humble-eigen3-cmake-module python3-scipy python3-opencv
./ros2_ws/scripts/build_odom.sh
source ros2_ws/install/setup.bash
```

构建脚本默认使用两个编译任务，低内存机器可设置 `JOBS=1`。VINS 使用 Ceres CPU 求解器，直接读取 mono8。默认优先使用 Jetson 的 `/usr/local/lib/cmake/opencv4`，可用 `OpenCV_DIR` 指定其他位置。板载验证使用 Ceres 2.0、OpenCV 4.10、系统 DepthAI ROS 驱动 2.12.2。构建范围限于三路里程计及其车载依赖，跳过 depthai-ros 源码、global_fusion、loop_fusion 和导航组件。

## 运行与分包

先确认底盘停车，串口与相机空闲，ROS 域内没有其他控制器发送 /cmd_vel。运行脚本会启动底盘反馈和速度订阅，遥控器需另行启动。

```bash
# 终端一，在仓库根目录执行
./ros2_ws/scripts/run.sh
# 等价 ROS 入口，需先加载 ros2_ws/install/setup.bash
# ros2 launch ugv_odom three_odom.launch.py

# 终端二，待 VINS 显示 Initialization finish! 后开始
./ros2_ws/scripts/record.sh square_01
```

每段动作前后静止数秒。在录包终端按 Ctrl+C 并等待写入完成，换标签即可继续。全部结束并停车后，可先在终端二执行 `./ros2_ws/scripts/stop_camera.sh`，再在终端一按 Ctrl+C。预先停止相机可降低 DepthAI 容器退出超时的风险。

脚本以仓库内的 `data/` 保存本机数据。录包在 `drive_tests/`，VINS 配置快照和轨迹在 `vins/`。可在两个终端设置同一绝对路径 `UGV_DATA_DIR`。直接用 ros2 launch 或 ros2 run 时，未指定该变量的 VINS 与 OAK 工具默认写到 `~/.ros/jetrover/`。

## 迁移到另一台车

默认标定仅对应相机 1944301041C9067E00 和当前安装位置。换设备后复制 `ros2_ws/src/ugv_vins/config/` 至本机配置目录，在 oak.yaml 更新 MXID，替换左右目内参、IMU 外参和时间差。使用新车的相机安装外参 JSON，检查 URDF 中的雷达外参。底盘串口和雷达端口可单独覆盖。

```bash
./ros2_ws/scripts/run.sh base_port:=/dev/ttyTHS1 lidar_port:=/dev/ttyACM0     vins_config:="$PWD/data/robot2/vins" oak_extrinsics:="$PWD/data/robot2/oak_ld06.json"
```

## 目录和话题

| ros2_ws/src 下的包或子模块 | 用途 |
|---|---|
| ugv_bringup | ESP32 串口、固定安装 URDF 和 TF，发布 /odom/raw |
| ldlidar_stl_ros2 | LD06 驱动，发布 /scan |
| depthai-ros、ugv_oak | 相机驱动参考源码与 [OAK 标定工具](ros2_ws/src/ugv_oak/README.md) |
| [rf2o_laser_odometry](https://github.com/Yangyongyu0506/rf2o_laser_odometry/tree/jetrover) | 适配 LD06 可变点数、静态 TF 与车体速度，发布 /odom/laser |
| [VINS-Fusion-ROS2](https://github.com/Yangyongyu0506/VINS-Fusion-ROS2/tree/jetrover)、ugv_vins | OAK 双目和 IMU，发布 /vins/odometry 和 /vins/imu_propagate |
| ugv_odom | 三路联合启动，含 tools/verify_bag.py 和独立仿真测试 tools/test_rf2o.py |
| ugv_slam、ugv_nav | 建图与导航，单独部署 |

轮式独占 odom → base_footprint 动态 TF。激光位姿为 laser_odom → base_footprint。VINS 位姿为 vins_world → vins_body，参考点在 OAK IMU，平移按 RGB 光心近似。比较前要换算车体参考点、对齐起点和时间戳。VINS 没有填充角速度和有效协方差。

单独运行 VINS 可用 `ros2 launch ugv_vins oak_vins.launch.py`，离线回放时加 `camera:=false`。在独立 ROS 域仅回放左右校正图像和 /oak/imu/data，避免回放速度指令。校验三路静态采集可运行 `python3 ros2_ws/src/ugv_odom/tools/verify_bag.py <录包目录>`。

维护子模块时，先在对应 fork 的 jetrover 分支提交并推送，再在主仓库提交子模块指针。部署机器执行 `git pull --ff-only` 和 `git submodule update --init --recursive` 后重新构建。

## 串口协议摘要

与固件 `base_driver/ROS_Driver/json_cmd.h` 的命令表对应，一行一个 JSON 对象（`\n` 结尾）。上位机常用命令：

| T | 含义 | 关键字段 |
|---|---|---|
| 1 | 左右轮目标速度 (m/s) | `L`, `R` |
| 13 | ROS 差速控制（`cmd_vel` 主路径） | `X` (m/s), `Z` (rad/s) |
| 0 | 紧急停止 | — |
| 131 | 底盘反馈流开关 | `cmd` |
| 142 | 反馈流间隔 (ms) | `cmd` |
| 132 | LED/探照灯 PWM | `IO4`, `IO5` |
| 134 | 云台绝对角度移动 | `X`(yaw°), `Y`(pitch°), `SX`, `SY` |
| 210 | 舵机扭矩开关 | `cmd` |
| 502 | 设置舵机中位 | `id` |

当前底盘通过 T=1001 反馈位姿、速度、电压和 IMU。修改协议时同步核对 ESP32 固件与 ugv_bringup 的 serial_node。Jetson 部署笔记见 [Note.md](Note.md)。
