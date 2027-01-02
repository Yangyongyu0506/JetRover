# JetRover — UGV 上位机 ROS 2 工作区

Jetson Orin Nano Super，Ubuntu 22.04，ROS 2 Humble。当前 UGV Rover 使用 ESP32 底盘、LD06 和车体前方固定安装的 OAK-D Lite。底盘通过 230400 baud UART 交换逐行 JSON。主仓库固定六个 Git 子模块的提交。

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
sudo apt install alsa-utils libceres-dev libeigen3-dev libboost-all-dev libopencv-dev nlohmann-json3-dev     ros-humble-cv-bridge ros-humble-tf2-geometry-msgs ros-humble-robot-state-publisher     ros-humble-rosbag2 ros-humble-eigen3-cmake-module python3-scipy python3-opencv
./ros2_ws/scripts/build_odom.sh
source ros2_ws/install/setup.bash
```

LD06、RF2O 和 VINS 的车载改动都已提交到各自的 `jetrover` 分支。主仓库固定具体提交，构建时无需应用补丁。更新前检查 `git status` 和子模块内的改动，然后在根目录执行以下命令。

```bash
git pull --ff-only
git submodule sync --recursive
git submodule update --init --recursive
./ros2_ws/scripts/build_odom.sh
```

默认雷达端口为 `/dev/ttyACM0`。其他机器可用 `./ros2_ws/scripts/run.sh lidar_port:=/dev/ttyUSB0` 覆盖。单独启动 LD19 时也可传入同名参数。

构建脚本默认使用两个编译任务，低内存机器可设置 `JOBS=1`。VINS 使用 Ceres CPU 求解器，直接读取 mono8。默认优先使用 Jetson 的 `/usr/local/lib/cmake/opencv4`，可用 `OpenCV_DIR` 指定其他位置。板载验证使用 Ceres 2.0、OpenCV 4.10、系统 DepthAI ROS 驱动 2.12.2。构建范围限于三路里程计及其车载依赖，跳过 depthai-ros 源码、global_fusion、loop_fusion 和导航组件。

## 从源码部署 Nav2 和 SLAM Toolbox

Jetson 从子模块构建 Nav2 和 SLAM Toolbox。Humble 的 `ros-humble-slam-toolbox` 依赖二进制版 `ros-humble-nav2-map-server`，请勿单独装回。迁移旧机器时先模拟卸载并检查受影响的包，保留源码构建依赖，避免运行 `apt autoremove`。

```bash
# 从仓库根目录执行。首次部署可用已初始化的 rosdep 补齐外部依赖
source /opt/ros/humble/setup.bash
rosdep install --from-paths $(colcon list --base-paths ros2_ws/src/{navigation2,slam_toolbox,ugv_nav} --packages-skip nav2_system_tests --paths-only) --ignore-src --rosdistro humble
./ros2_ws/scripts/build_nav2.sh
source ros2_ws/install/setup.bash
./ros2_ws/scripts/build_nav2.sh --check
```

构建默认使用两个编译任务，内存紧张时设置 `JOBS=1`。脚本跳过仿真测试包 `nav2_system_tests`，并检查每个运行包是否解析到本工作区的 `install/<包名>`。更新这两个子模块的版本后重新运行构建脚本。

Jetson 默认使用组合模式（`use_composition:=True`）。本仓库的 Nav2 fork 在 `bringup_launch.py` 中使用 Humble 的 `component_container_mt`，让定位和导航组件共用一个进程和多线程执行器。生命周期管理器卸载时会注销关闭回调。需要分进程调试时可传入 `use_composition:=False`。

## 运行与分包

先确认底盘停车，串口与相机空闲，ROS 域内没有其他控制器发送 /cmd_vel。运行脚本会启动底盘反馈和速度订阅，遥控器需另行启动。

```bash
# 终端一，在仓库根目录执行
./ros2_ws/scripts/run.sh
# 等价 ROS 入口，需先加载 ros2_ws/install/setup.bash
# ros2 launch ugv_odom three_odom.launch.py

# 终端二，听到 Odometry initialization complete 后开始
./ros2_ws/scripts/record.sh square_01
```

每段动作前后静止数秒。在录包终端按 Ctrl+C 并等待写入完成，换标签即可继续。全部结束并停车后，可先在终端二执行 `./ros2_ws/scripts/stop_camera.sh`，再在终端一按 Ctrl+C。预先停止相机可降低 DepthAI 容器退出超时的风险。

脚本以仓库内的 `data/` 保存本机数据。录包在 `drive_tests/`，VINS 配置快照和轨迹在 `vins/`。可在两个终端设置同一绝对路径 `UGV_DATA_DIR`。直接用 ros2 launch 或 ros2 run 时，未指定该变量的 VINS 与 OAK 工具默认写到 `~/.ros/jetrover/`。

### 四轮底盘显示

Foxglove 的 3D 面板中，将 **Scene → Mesh up-axis** 设为 **Z-up**，重新加载
`/robot_description` 并使用 TF 驱动模型。以 `base_footprint` 为固定坐标系时，
从侧面应看到前后两个轮子，雷达位于车顶。Y-up 会让 STL 车身和轮子侧翻。

底盘没有上报四轮关节角。`ugv_bringup` 默认以 10 Hz 发布四轮零位到
`/joint_states`，由 `robot_state_publisher` 生成轮子 TF。零位只用于显示，
不表示实测转角。接入轮角数据时，给 `bringup.launch.py` 传入
`publish_wheel_rest_pose:=false`，避免同一关节有两个数据源。

### 轻量录制与离线建图

在 `~/UGV_Rover/ros2_ws` 操作。首次部署时确认已安装 `ros-humble-cartographer-ros`，
加载 ROS 2 Humble 环境后执行 `colcon build --packages-select ugv_slam`。
采集时仅运行里程计和一个遥控器，关闭建图及全局定位。

```bash
# 终端一，保持静止直到听到初始化语音
./scripts/run.sh odom_source:=fused
# 终端二
./scripts/record.sh --map room01
```

确认录制器订阅了五个话题再行驶。首尾静止数秒，尽量重访已走过的路段。
停车后在终端二按 Ctrl+C 并等写盘完成，再关闭终端一。轻量包保存在
`data/map_bags/`，只含 `/tf`、`/tf_static`、`/imu/data_raw`、`/scan` 和 `/odom`。
它保留行驶时选定的公共里程计。扫描和固定外参也可用于单独重跑 RF2O。
若需重算 VINS 或三路融合，请去掉 `--map`，保留双目、相机 IMU 和底盘原始里程计。

推荐直接执行录制器打印的完整离线命令。若只有一个标签为 `room01` 的录包，也可指定新输出目录。

```bash
source install/setup.bash
ros2 run ugv_slam offline_map ../data/map_bags/*-room01 -o ../data/maps/room01
```

离线程序读取已完成的 SQLite3 录包，也可从全量行驶包筛选同样的输入。
默认沿用在线建图的激光和里程计配置，追加 `--imu` 可启用底盘 IMU。
仅在临时包里把 IMU 命名为 `/imu`，预加载固定外参并排除旧的全局 TF。
使用本机独立 ROS 域 88，可通过 `--domain` 选择空闲域。程序不打开硬件或回放速度指令。

每次运行同时保存两种地图及 `cartographer.log`，无需另开地图保存节点。

| 文件 | 用途 |
| --- | --- |
| `map.pbstream` | Cartographer 优化后的建图状态，包含轨迹与子图，供后续加载。 |
| `map.yaml`、`map.pgm` | 从同一状态导出的 5 cm 栅格地图。Nav2 地图服务器加载 YAML，按相对路径读取同目录的 PGM，迁移时一起复制。 |

省略 `-o` 时在录包旁生成以 `-map` 或 `-imu-map` 结尾的新目录，已有目录不会被覆盖。

### 在已有地图上导航

在 Jetson 的 `~/UGV_Rover/ros2_ws` 分终端执行。首次部署先按上文构建里程计与 Nav2，
安装 Cartographer。导航只使用公共的 `/scan`、`/odom` 和 TF，不启动底盘、建图、里程计或可视化。

```bash
# 终端 1，单独启动里程计和传感器
./scripts/run.sh
# 终端 2，以下两个入口只选一个
source install/setup.bash
ros2 launch ugv_nav nav2_amcl.launch.py
# 或
ros2 launch ugv_nav nav2_cartographer.launch.py
```

另开 Foxglove，在 3D 面板启用 `/map`、`/tf_static` 和 `/tf`，将 **Display frame** 设为 `map`。
如手动指定 **Fixed frame**，也选择 `map`。显示 `/scan` 和 `/plan`。保持停车，关闭在线建图和其他速度发布者。
两个入口在启动时读取所选地图 YAML 的 `origin: [x, y, yaw]`，通过 `/tf_static` 发布
`map → map_grid_origin`，让 3D 面板在定位前就能识别 `map`。子坐标系表示栅格原点。
在初始定位完成前，车体和雷达还不能叠加到地图上。

1. 选择 **Publish 2D pose estimate**，向 `/initialpose` 发 `geometry_msgs/msg/PoseWithCovarianceStamped`，
   在地图上指定车体中心和朝向。已知起点坐标时，也可以用 **Publish** 面板直接向该话题发送位姿。
   AMCL 使用协方差，Cartographer 使用二维位姿初始化相对冻结地图的新轨迹。
2. 核对激光与墙面重合、`map → odom → base_footprint` 连通，等待
   `ros2 service call /lifecycle_manager_navigation/is_active std_srvs/srv/Trigger {}` 返回 `success: true`。
3. 选择 **Pose**，向 `/goal_pose` 发 `geometry_msgs/msg/PoseStamped`。两条输入的 `header.frame_id` 均为 `map`。
   `bt_navigator` 直接触发 `/navigate_to_pose`，从 `/navigate_to_pose/_action/status` 查看结果。
   控制和恢复指令经 `/cmd_vel_nav` 平滑后输出 `/cmd_vel`（Twist）。
4. 重新定位前先结束当前导航并停车。切换实验先停止原导航入口，再重新发布初始位姿。
   仅验证定位时加 `mode:=localization`，此模式没有目标导航动作。

若找不到 `map`，在已加载工作区的终端检查静态地图和栅格原点。地图在激活时发布一次，
晚订阅需请求可靠、持久的消息。`ros2 topic hz /map` 缺少连续帧时无法计算频率。

```bash
ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --field info \
  --qos-reliability reliable --qos-durability transient_local --qos-depth 1
ros2 run tf2_ros tf2_echo map map_grid_origin
```

确认 Foxglove 的 `/tf_static` 订阅正常。不要手动补静态 `map → odom`，该变换由当前定位算法独占。

两个入口默认 `map_name:=home`、`use_composition:=True`。可传 `use_composition:=False` 以独立进程运行，
回放时传 `use_sim_time:=true`。默认参数见 [nav2.yaml](ros2_ws/src/ugv_nav/config/nav2.yaml)，
可用 `params_file:=/绝对路径/参数.yaml` 覆盖。全局代价地图跟随地图分辨率，局部窗口为 3 × 3 m、0.025 m/格。
车体半径 0.19 m，膨胀半径 0.40 m，代价系数 5.0。
NavFn A* 配合 RPP，前进最高 0.30 m/s，转速上限 1.0 rad/s，到达容差 0.10 m 和 0.15 rad。
Nav2 首次进入位置容差后锁定位置判据，再检查朝向。以导航动作成功为准，停车后的定位估计可能继续变化。
默认恢复动作包括旋转和倒车，实车操作前留出空间。`run.sh` 默认关闭底盘角速度死区，旧设置用 `yaw_deadband:=0.2`。

地图优先从 `src/ugv_nav/map/<名称>/` 读取，无源码的独立部署读取 `share/ugv_nav/map/`。
两个入口都由地图服务器发布 `map.yaml` 与相邻的 `map.pgm`。Cartographer 还需同地点、同坐标的
`map.pbstream`，仅加载冻结状态。修改 PGM 不会同步修改位姿图。私有地图单独部署，不随 Git 克隆。

#### 不接硬件的导航检查

在 Jetson 上进入 `ros2_ws`、加载 `install/setup.bash` 后运行 `python3 scripts/check_navigation.py`。
它使用独立的本机 ROS 域、当前 `home` 地图和模拟雷达、底盘，分别验证组合、独立进程和仅定位模式。
检查默认地图上的固定测试点，地图大幅修改后应复核这些点。可指定 `--backend amcl --mode composition`。
HTML 报告输出至 `../data/navigation-*/report.html`。

另可用 `python3 scripts/check_navigation.py --bag ../data/map_bags/<home建图录包>` 对照两套定位。
此离线工具复用 `ugv_slam` 的录包读取函数，不启动建图。默认按原速回放前 90 秒，
`--seconds 0 --rate 4` 以四倍速筛查整包。只回放指定传感器和车体变换，使用冻结轨迹的首个位姿初始化。
倍速仅压缩发包间隔，保留传感器时间戳和对应的 `/clock`。每 0.2 秒查询一秒前的 TF，
缺失时在后续最多四秒内复查，原始缺失仍计入报告。若 TF 连续缺失或发包明显积压，请按原速复查。
加 `--backend cartographer` 可单独复查 Cartographer。倍速下后台优化可能积压，
离线检查会在回放后给它最多十分钟完成优化，单独统计退出耗时。
安装 `python3-psutil` 后，报告还会按墙钟每秒采样独立定位进程的 CPU 与常驻内存。
100% 代表一个 CPU 核心。比较开销时使用相同的原速录包，统计不包括启动、关停、回放器和其他节点。
轨迹差异用于检查数据和坐标系的一致性，不能作为独立真值。

### 在本地电脑逐格修图

仅电脑使用 [PGM_EDITOR](https://github.com/AIbya123/PGM_EDITOR)。
仓库忽略 `tools/PGM_EDITOR/`，Jetson 和导航包无需安装它。在本地仓库根目录执行。

```bash
# 仅新电脑需要下载编辑器
git clone https://github.com/AIbya123/PGM_EDITOR.git tools/PGM_EDITOR
git -C tools/PGM_EDITOR checkout --detach 71132860d92b893769b225baf67f01c200af588f

# 选择已有本地地图
python3 tools/PGM_EDITOR/serve.py --host 127.0.0.1 --dir ros2_ws/src/ugv_nav/map/home
```

打开 [本机编辑页面](http://127.0.0.1:8765/?open=map.pgm)。滚轮放大，按 B 选择画笔，
把默认 12 px 改为 **1 px**。按 1、2、3 选择障碍、空闲、未知，L 补直线，Ctrl+Z 撤销。
本图一格 5 cm。现场不确定处先标未知。保持原点、分辨率和阈值。Ctrl+S 在本地保存
PGM 和 YAML，备份在地图目录的 `.mapedit_backup/`。重新打开核对后，按 Ctrl+C 结束服务。

本地与车载地图各自独立。确认目标仍是对应版本、停止导航后，可单独同步两份地图数据。
以下命令在本地仓库根目录执行，接收端会备份被替换的文件。仅改像素时保留原 `map.pbstream`。

```bash
mapdir=ros2_ws/src/ugv_nav/map/home
rsync -rt --checksum --delay-updates --backup --backup-dir=".mapedit_backup/$(date +%Y%m%d-%H%M%S)" \
  "$mapdir/map.pgm" "$mapdir/map.yaml" "waveshare:/home/nvidia/UGV_Rover/$mapdir/"
```

重启导航即可加载新图。改图不会更新 Cartographer 的子图或轨迹。

### 用优化轨迹与原始扫描重绘

在 Jetson 的 `~/UGV_Rover/ros2_ws` 执行。使用同一次采集的单轨迹状态和原始轻量包。

```bash
source install/setup.bash
ros2 run ugv_slam rebuild_grid ../data/map_bags/20270101-175548-home \
  --state src/ugv_nav/map/home/map.pbstream \
  --min-range 0.15 --max-range 5 --resolution 0.05 \
  -o ../data/maps/home-review
```

`rebuild_grid` 调用 Cartographer 的 [Assets Writer](https://google-cartographer-ros.readthedocs.io/en/latest/assets_writer.html)，
按已优化的轨迹和包内安装外参重新投射激光，独立累计命中与空闲证据。
`offline_map --imu` 生成的状态重绘时也须加 `--imu`，保持跟踪坐标系一致。
减小最大量程可以减少远处掠射的影响，也会减少远处覆盖。重绘不会改变轨迹，
要调整回环或里程计约束时再运行 `offline_map`。

输出目录必须是新目录。检查 `map.pgm`、`map.yaml` 和 `assets_writer.log`。
重绘可能改变原点和尺寸，不能只换图片。建议审核后将两份新文件和原有匹配的
`map.pbstream` 放入新的 `src/ugv_nav/map/<名称>/`，通过 `map_name` 选用，保留原图和手工修改。

## VINS 启动与故障恢复

三路启动和 `oak_vins.launch.py mode:=vio` 默认启用 `rover_guard`。启动时保持底盘静止并让双目看到有纹理的场景。程序检查至少 0.6 秒平稳 IMU 与连续低光流双目帧，再验证 8 帧解算结果。听到初始化提示再行驶。直接运行 `vins_node` 时需另加 `--ros-args -p rover_guard:=true -p oak_rectified:=true`。纯双目模式不启用这套检查。

```bash
source ros2_ws/install/setup.bash
ros2 topic echo /vins/health --once
```

`record.sh` 会录制 `/vins/health`。消息为 JSON 格式的 `std_msgs/String`，含状态、原因、代次 `epoch`、运动初始化标志 `motion_bootstrap`、当前帧有效内点数 `current_inliers`、跟踪数、双目匹配数、剔除数、平均重投影误差、速度和 IMU 偏置范数。

| state | 含义与处理 |
|---|---|
| waiting | 等待合格双目和 IMU 窗口、验证新解或暂停弱跟踪输出。持续等待时停车并检查光照和遮挡。 |
| tracking | 校验通过，输出优化位姿和 IMU 预测。 |
| reset | 旧代次结束，暂停输出并重新初始化。下游清除视觉增量参考。 |

跟踪变弱时，优化解和预测一起暂停。单帧异常后可在下一帧恢复。连续弱帧须通过多帧复核和运动连续性检查。长时间丢失或连续三帧几乎没有视觉约束时重置。短暂失锁后可在低动态运动中用近期重力和陀螺偏置、双目 PnP 与陀螺增量重新初始化，失败则继续等待。此过程只使用 OAK 双目与 IMU。

用 `./ros2_ws/scripts/run.sh motion_recovery:=false` 限制为静止重启。另可传 `oak_rectified:=false` 关闭校正双目前端增强。适用条件与故障注入见 [VINS 恢复说明](ros2_ws/src/ugv_vins/RECOVERY.md)。

预测距离最近优化时刻超过 250 ms 时暂停，视觉持续中断超过 1 秒或后端测量间隔超过 400 ms 时重置。IMU 间隔超过 80 ms、非法测量或估计速度超过 2 m/s 也会触发重置。这些阈值针对本车。保护不会控制电机，传感器完全断流时仍需检查消息新鲜度。

每次重置都会创建新视觉原点。首段保存为 `vio.csv`，恢复后使用 `vio_reset_<epoch>.csv`。下游应按代次分段，避免对跨重置的两帧直接求差。首次初始化语音只播放一次。

在 Jetson 上验证前先加载工作区。下列回归使用以约 19 秒静止开始的 `timing_01` 单文件 SQLite 录包。测试使用独立 ROS 域和话题命名空间，只取左右目与 OAK IMU，并模拟启动转动、异常测量、图像遮挡和 IMU 中断。

```bash
cd ros2_ws
colcon test --packages-select vins
colcon test-result --test-result-base build/vins --verbose
python3 src/ugv_vins/tools/test_recovery.py ../data/drive_tests/20261227-223043-timing_01
python3 src/ugv_vins/tools/test_recovery.py --motion ../data/drive_tests/20261227-231219-vins_reliability_01
```

在 `ros2_ws` 下重算完整录包。回放只读取校正双目与 OAK IMU，以原速在独立本机 ROS 域及命名空间中执行。无需启动 `run.sh`。每次指定新目录，保留配置、内存采样、消息计数和输出包。对照时按原底盘时钟统计运动期间有同帧健康状态且不超过 160 ms 的优化解。该比例衡量测量时间覆盖，无法代表实机接收延迟。

```bash
source install/setup.bash
bag=../data/drive_tests/20261227-231219-vins_reliability_01
out=$(mktemp -d ../data/vio-check-XXXXXX)
python3 scripts/replay_vins.py "$bag" --output "$out/full"
python3 scripts/compare_recovery.py "$bag" "$out/full/results"
# 只在回放时将第 365–370 秒的左右图像置黑，保留 IMU
python3 scripts/replay_vins.py "$bag" --start 335 --end 425 \
  --blackout 365 370 --output "$out/masked"
python3 scripts/compare_recovery.py "$bag" "$out/masked/results" --start 335 --end 425
```

旧包没有 `/vins/health` 时用 `--replays-only` 跳过原视觉输出。局部回放的 `--start` 和 `--end` 只限定比较脚本的运动覆盖统计，位姿数量和间隔描述各自的完整输出流。

回放输入晚于原定时刻超过 150 ms 时，脚本停止并写入 `input_failure.json`，避免集中补发积压图像。该门限由 `--max-lateness-ms` 设置，仅用于检查回放调度。成功后才会生成可供比较的 `results/`。异常退出时保留 `incomplete/` 供排查。

## 里程计时间对齐

LD06 按采集顺序发布 `/scan`，角度递减，时间递增。时间戳为串口收包时间插值得到的首束时刻。RF2O 保留对应扫描时间，使用真实帧间隔计算速度。详见 [时间补偿与实车复测](ros2_ws/src/ugv_odom/README.md)。

`run.sh` 默认启动 `time_aligner`，以 RF2O 的频率发布同一测量时刻的三路 `nav_msgs/Odometry`。各路坐标系、原点及参考点仍然独立。节点不发布 TF，不接管控制。

| 对齐话题 | 数据来源 | 时间处理 |
|---|---|---|
| `/odom/aligned/laser` | `/odom/laser` | LD06 首束时刻加 80 ms，作为本车的对齐时刻 |
| `/odom/aligned/base` | `/odom/raw` | 在采样时刻插值，最大跨度 60 ms |
| `/odom/aligned/vins` | `/vins/imu_propagate` | IMU 时间加 25 ms 后插值，最大跨度 40 ms |

雷达偏移取自本车转停与行驶录包的联合拟合，参考时钟为 `/odom/raw`。旧驱动按发布时刻打戳，回放到在线对齐节点时需传入 `laser_offset_ms:=-75.0`。VINS 优化位姿使用图像时间，离线补偿为 +15 ms。高频预测使用 IMU 时间，两者相差约 10 ms。处理对齐话题时不要再次补偿，也不要把预测和优化结果当成独立观测。插值保留邻近样本协方差，VINS 原始零协方差不能直接用作融合权重。

同步输出约 10 Hz。任一路缺少插值区间、优化位姿超过 250 ms 未更新或样本过旧时跳过该组。VINS 优化或预测的三维线速度非有限或超过本车 2 m/s 上限时，清空视觉插值缓存并等待有效更新。原始话题保留异常值供诊断。通过 `run.sh align_odom:=false` 关闭对齐，或传入 `laser_offset_ms:=80.0 prediction_offset_ms:=25.0` 调整偏移。

`record.sh` 对上述里程计采用短队列、尽力传输，拥塞时可能丢帧。录制结束后运行以下检查。它显示消息到达频率、接收时间与原始或已校正时间戳的差值及最大帧间隔。默认 P99 超过 250 ms、时间倒退或录到的激光时间戳匹配率低于 95% 时返回非零。自定义激光偏移时同步指定 `--laser-offset-ms`。

```bash
python3 ros2_ws/src/ugv_odom/tools/check_timing.py "data/drive_tests/录包目录名" --require-aligned
source ros2_ws/install/setup.bash
python3 ros2_ws/src/ugv_odom/tools/verify_bag.py "data/drive_tests/录包目录名"
```

时间检查只验证消息传输和配对。第二条检查脚本还核对位姿、VINS 速度和 TF，适用于单个 SQLite3 文件。若速度异常，请隔离视觉结果，保留双目与 IMU 数据供离线重算。录包器以 volatile 持久性订阅 `/cmd_vel`，兼容先启动 Foxglove 再启动键盘遥控的顺序。

## 底盘 IMU 角速度控制

Rover 新固件支持由 ESP32 执行的 25 Hz 陀螺仪角速度 PI 外环，原有编码器轮速 PID 以 50 Hz 工作。`serial_node` 在每条 `T=13` 速度指令中发送 `yaw_pi` 布尔值，默认开启。启动时可用 `./ros2_ws/scripts/run.sh use_yaw_pi:=false` 对照。切换前先停车，参数在下一条速度指令上生效。

```bash
source ros2_ws/install/setup.bash
ros2 param set /serial_node use_yaw_pi true
ros2 topic echo /base/motor_control
```

上电后保持静止至少 3 秒供陀螺仪校准。`record.sh` 会录制 `/base/motor_control`。其中 `status[0].message` 为 `bypass`（停车、关闭或直接轮速控制）、`fallback`（等待有效陀螺仪数据，使用原差速控制）或 `active`（外环工作）。`values` 包含左右轮速度目标和实测值，单位 m/s。旧固件没有 `yp/tl/tr` 字段时，该话题没有消息，不能从参数值推断实际启用状态。

## 扬声器

`ugv_bringup/speaker_node` 使用 `aplay` 离线串行播放英文提示。每个阶段就绪后播报一次。

| 提示语 | 自动触发条件 | 服务 |
|---|---|---|
| Radio initialization complete | 语音节点初始化完成 | `/speaker_node/radio` |
| Odometry initialization complete | `three_odom.launch.py` 收到最近一秒内的有效 `/odom`、`/odom/laser` 和 `/vins/odometry` 位姿 | `/speaker_node/odometry` |
| Navigation initialization complete | AMCL 或 Cartographer 导航入口的定位和导航生命周期管理器均通过 `is_active` 检查 | `/speaker_node/navigation` |

里程计和导航 launch 通过 `ExecuteProcess` 启动独立的 `ugv_bringup/announce_ready` 服务客户端。
客户端等待语音服务最多 12 秒，服务可用后等待对应阶段就绪，发送一次请求后退出。
单独启动 `bringup.launch.py` 只播报 Radio。导航复用已有语音节点，`mode:=localization` 不播报导航完成。

默认声卡为 `plughw:CARD=Device,DEV=0`。在另一台车上用 `aplay -L` 确认设备名，再通过 `./ros2_ws/scripts/run.sh speaker_device:=设备名` 指定。静音启动用 `./ros2_ws/scripts/run.sh use_speaker:=false`。两个导航入口也接受 `use_speaker:=false`，可单独关闭导航提示。

```bash
source ros2_ws/install/setup.bash
# 已启动整车时，直接调用服务重播
ros2 service call /speaker_node/radio std_srvs/srv/Trigger '{}'
ros2 service call /speaker_node/odometry std_srvs/srv/Trigger '{}'
ros2 service call /speaker_node/navigation std_srvs/srv/Trigger '{}'
# 也可单独启动扬声器，跳过启动提示，在另一个终端调用上面的服务
ros2 run ugv_bringup speaker_node --ros-args -p auto_announce:=false
```

三条 `ugv_bringup/sounds/*_initialization.wav` 由 FFmpeg Flite 的 `slt` 英文声音合成，
格式为 16 kHz 单声道 PCM16。原有 `/speaker_node/play` 服务仍可手动播放
`wav_file` 指定的本地 WAV，默认是 `sounds/initialization.wav`。

## 在线自适应里程计

`./ros2_ws/scripts/run.sh` 默认启动 `ugv_localization/online_fusion`。它按有效底盘反馈发布约 50 Hz 的 `/odom/fused`，并以 5 Hz 发布 JSON 诊断 `/odom/fusion_status`。两者都由 `record.sh` 录制。

Cartographer 和 Nav2 统一使用 `/odom` 与 `odom → base_footprint`，均由 `odom_interface` 发布。默认使用底盘位姿并并行评估融合，可加 `use_fusion:=false` 关闭评估。测试融合接管时改用 `./ros2_ws/scripts/run.sh odom_source:=fused`。详见[接口约定、无硬件回放与验收](ros2_ws/src/ugv_odom/README.md)。

在另一个终端检查运行情况。手动行驶时先静止，待初始化后走直线、转弯、停车再起步，最后静止数秒。终点自由。

```bash
cd ~/UGV_Rover/ros2_ws
source install/setup.bash
ros2 topic echo /odom/fusion_status --once
./scripts/record.sh fusion_drive_01
# 停车并在录包终端按 Ctrl+C，写盘完成后执行
python3 scripts/check_fusion.py ../data/drive_tests/*-fusion_drive_01
```

检查 `base.outputs` 是否随底盘反馈增长。运动时观察 `laser.updates`、`vins.updates` 和各自的 `gain`。静止时出现 `quiet` 或 `stationary_hold` 属正常情况。视觉丢失时仍可用底盘和激光，底盘断流时停止输出。详见[融合输入、诊断与回放](ros2_ws/src/ugv_localization/README.md)。

## 离线里程计融合对照

### 自适应增量融合

每条有效底盘反馈产生一次输出。RF2O 和 VINS 按测量时刻计算车体增量，在短历史窗口中校正并重积分。视觉质量取决于健康状态及当前帧约束，激光质量结合前向近场遮挡、无效回波、几何分布和扫描重叠。程序按到达顺序处理，不等待三路齐全。输出为离线实验文件，未接管车体 TF 或在线控制。

```bash
cd ~/UGV_Rover/ros2_ws
source install/setup.bash
bag=../data/drive_tests/20261227-231219-vins_reliability_01
out=$(mktemp -d ../data/odom-check-XXXXXX)
ros2 run ugv_localization adaptive_fusion "$bag" --output "$out/observed"
python3 scripts/evaluate_adaptive.py "$out/observed"
python3 scripts/stress_adaptive.py --seeds 5 --output "$out/stress.csv"
```

在 `trajectory.csv` 对比底盘、固定权重和自适应轨迹。用 `updates.csv` 的 `gain_x`、`gain_y`、`gain_yaw` 检查各轴实际增益。替换重算 VINS 时，选择映射到原包的回放接收时间或显式指定假设延迟，详见 [离线融合说明](ros2_ws/src/ugv_localization/README.md)。

### 旧版 EKF 对照

在 Jetson 上使用以下命令。脚本直接读取 rosbag2 的 SQLite 数据，无需连接硬件，不启动控制节点或发布 `/cmd_vel`。

```bash
cd ~/UGV_Rover/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ugv_localization
bags=(../data/drive_tests/20261227-20*-fused_*)
./scripts/offline_fusion.sh "${bags[@]}"
./scripts/offline_fusion.sh "${bags[@]}" --no-offsets
./scripts/offline_fusion.sh "${bags[@]}" --base-yaw-only
```

离线工具按本车 `/scan` 的角度方向选择 RF2O 补偿。首束时钟用 +80 ms，旧发布时钟用 −75 ms，VINS 优化解用 +15 ms。`--no-offsets` 关闭时间补偿。`--base-yaw-only` 让融合器只用底盘角速度，保留激光和视觉线速度。参数与算法见 [ugv_localization](ros2_ws/src/ugv_localization/README.md)。

每次运行新建 `data/fusion_runs/` 下的独立目录。打开 `report.html` 查看轨迹，`metrics.csv` 汇总底盘原始轨迹、底盘 + RF2O 和底盘 + RF2O + VINS 的首尾差值。各包子目录含 `trajectory.csv` 和 `diagnostics.json`。新采集时将上面的目录参数换成实际录包路径。

`scripts/fusion_endpoints_20261227.csv` 保存六段录包在车体初始坐标系下的激光首尾配准结果和双目首尾估计。航向以度计，`turns` 表示另加的有符号整圈数。参考只参与评估，按完整录包目录名匹配。新包没有参考时保留轨迹和转角，误差留空。可用 `python3 scripts/evaluate_fusion.py 结果目录 --references 自定义参考.csv` 重新计算。评估假设首尾各静止一秒，既不强制闭环，也不把传感器配准当成外部真值。

## 迁移到另一台车

默认标定仅对应相机 1944301041C9067E00 和当前安装位置。换设备后复制 `ros2_ws/src/ugv_vins/config/` 至本机配置目录，在 oak.yaml 更新 MXID，替换左右目内参、IMU 外参和时间差。使用新车的相机安装外参 JSON，检查 URDF 中的雷达外参。底盘串口和雷达端口可单独覆盖。

```bash
./ros2_ws/scripts/run.sh base_port:=/dev/ttyTHS1 lidar_port:=/dev/ttyACM0 \
  vins_config:="$PWD/data/robot2/vins" oak_extrinsics:="$PWD/data/robot2/oak_ld06.json" \
  oak_rectified_json:="$PWD/data/robot2/rectified.json"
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
| ugv_localization | 在线发布 /odom/fused 和 /odom/fusion_status，离线对照自适应融合、固定权重和 EKF |
| [navigation2](https://github.com/Yangyongyu0506/navigation2/tree/humble) | ROS 2 Humble 的 Nav2 导航栈源码，单独构建 |
| [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox/tree/2.6.10) | 2.6.10，与 Nav2 一起从源码构建 |
| ugv_slam、ugv_nav | 建图与导航，单独部署 |

激光位姿为 laser_odom → base_footprint。VINS 位姿为 vins_world → vins_body，参考点在 OAK IMU，平移按 RGB 光心近似。这两路不发布车体 TF。比较前要换算车体参考点、对齐起点和时间戳。VINS 没有填充角速度和有效协方差。

单独运行 VINS 可用 `ros2 launch ugv_vins oak_vins.launch.py`，离线回放时加 `camera:=false`。在独立 ROS 域仅回放左右校正图像和 /oak/imu/data，避免回放速度指令。校验三路静态采集可运行 `python3 ros2_ws/src/ugv_odom/tools/verify_bag.py <录包目录>`。

更新子模块时，先确认目标提交已推送到对应远端，再在主仓库提交子模块指针。`navigation2` 使用 `humble` 分支，VINS、LD06 和 RF2O 的 fork 使用 `jetrover` 分支。部署机器执行 `git pull --ff-only` 和 `git submodule update --init --recursive` 后重新构建。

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
