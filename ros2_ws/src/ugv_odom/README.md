# 里程计与导航联调

## 定位与 Nav2 的接口

导航只依赖下表的公共接口。切换估计器时保持 Nav2 配置不变。

| 接口 | 唯一发布方 | 使用约定 |
| --- | --- | --- |
| `map → odom` | 全局定位或建图节点，如 AMCL、Cartographer、SLAM Toolbox，同一时刻只选一个 | 只启动里程计时没有这条边。不要补静态单位变换。 |
| `odom → base_footprint`、`/odom` | `/odom_interface` | 同一帧的时间戳和位姿完全一致。`nav_msgs/msg/Odometry` 的速度在车体坐标系下表达。默认约 50 Hz，可靠、易失。 |
| `base_footprint → base_link → base_lidar_link` | `robot_state_publisher` | 固定外参通过 `/tf_static` 发布。`base_imu_link` 和 `3d_camera_link` 也挂在 `base_link` 下。 |
| `/scan` | LD06 | `sensor_msgs/msg/LaserScan`，坐标系为 `base_lidar_link`。 |
| `/cmd_vel` | 当前唯一的运动指令源 | 底盘订阅 `geometry_msgs/msg/Twist`。遥控和导航不要同时发车速。 |

Nav2 统一用 `base_footprint` 作为机器人基座，局部代价地图用 `odom`，全局用 `map`，里程计话题用 `/odom`。无需订阅 `/odom/raw`、`/odom/fused`、`/odom/laser`、`/odom/aligned/*` 或 VINS 话题。导航启动文件不要重复启动底盘、雷达、状态发布器或里程计接口。

在 Jetson 的 `~/UGV_Rover/ros2_ws` 选择一个入口。切换前停车并停止原启动程序，重新初始化全局定位。

| 启动命令 | 对外位姿 |
| --- | --- |
| `./scripts/run.sh` | 默认 `odom_source:=raw`。底盘提供位姿，融合并行运行供评估。 |
| `./scripts/run.sh odom_source:=fused` | 由在线融合提供位姿，保留底盘瞬时速度和协方差。 |
| `ros2 launch ugv_bringup bringup.launch.py use_oak:=false` | 加载 `source install/setup.bash` 后可单独运行底盘与雷达，无需相机、RF2O 或 VINS。 |

`./scripts/run.sh` 默认将底盘角速度死区设为 0，保留导航的小角度纠偏。所有通过此脚本启动的实验均生效。需要旧行为时使用 `./scripts/run.sh yaw_deadband:=0.2`。直接启动 `ugv_bringup` 仍默认使用 0.2 rad/s。

接口只订阅选中的一路。断流时停止更新，保留原时间戳，不自动切换轨迹。拒绝帧名错误、无效数值、重复或倒序、提前超过 20 ms 或过期至少 250 ms 的数据。仿真时钟回退时重新开始。只有选用 `raw` 才能在三路启动中设置 `use_fusion:=false`。单独执行 `serial_node` 只提供底盘原始数据，需要公共接口时另起 `ros2 run ugv_bringup odom_interface`。

### 无硬件联调

各终端进入 `~/UGV_Rover/ros2_ws` 并执行以下两条命令。使用与实车隔离的空闲域，所有消费端设置 `use_sim_time:=true`。

```bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
```

若需建图，先单独构建 `colcon build --packages-select ugv_slam` 并重新加载环境，然后运行 `ros2 launch ugv_slam ugv_cartographer.launch.py use_sim_time:=true`。只测局部里程计时跳过此步。另一终端回放已有录包。

```bash
ros2 launch ugv_odom replay_odom.launch.py \
  bag:=$PWD/../data/drive_tests/20261228-104209-ld_drive_01 odom_source:=raw
```

回放只提供 `/clock`、静态 TF、底盘里程计、扫描和底盘 IMU。改用 `odom_source:=fused` 会额外读取 RF2O、VINS 位姿和健康状态，按当前默认配置重新融合。启动文件不回放历史 `/tf`、`/odom`、`/odom/fused` 和速度命令，也不启动串口。

回放先合并录包内的固定外参，再发布测量数据，避免录制器发现 `/tf_static` 较晚导致开头缺少坐标变换。请勿同时启动实车的状态发布器。若固定外参在包内发生变化、缺少雷达安装链或存在静态 `map → odom`，回放会报错。

回放启动时，`/clock` 暂停在录包起点，等所选里程计节点订阅输入和时钟后再留 3 秒供下游发现话题，随后自动播放。启动超过 20 秒会报错。若要完整重录，请先开录制器。导航端应等到能按扫描时间查到 `map → base_lidar_link` 再启用全局导航。只做局部测试时检查 `odom → base_lidar_link`。

### 录制与验收

实车联调时保持各终端在实车 ROS 域。加载环境后运行 `ros2 param get /odom_interface odom_source` 确认来源，`ros2 topic info /odom -v` 应只有一个发布者。`ros2 run tf2_ros tf2_echo odom base_lidar_link` 应持续更新。多个节点可以发布不同的 TF 边。

```bash
# 示例对应 ./scripts/run.sh odom_source:=fused
./scripts/record.sh fusion_drive_01
# 停车、Ctrl+C 并等待写盘完成。默认底盘模式请用 --source raw
python3 scripts/check_odom.py --source fused ../data/drive_tests/*-fusion_drive_01
```

检查脚本要求未压缩的 SQLite3 包。选中源、`/odom`、对应 TF 的同戳匹配率和扫描时间覆盖率均须达到 99%，匹配数据必须一致。它也检查固定外参链、冲突父帧、TF 最大间隔和消息年龄。回放重录时给 `ros2 bag record` 加 `--use-sim-time`。历史包缺少 `/odom` 时先通过回放入口重录。接口检查不评估轨迹精度。

## LD06 与 RF2O 时间补偿

### 消息时间

- 本车的 LD06 顺时针扫描。驱动按采集顺序发布 `/scan`，角度从 2π 递减到 0，`time_increment` 为正。消费端按 `angle_min + i * angle_increment` 计算方位。内置计数器会回绕，首束时间由 Jetson 接收相邻串口包的系统时间插值估算，仍含传输延迟。
- `scan_time` 表示相邻两圈首束的时间差。单圈跨度由该圈首末采样确定，丢掉一圈也不拉长下一圈的光束间隔。刷新率由雷达决定，驱动以 250 Hz 检查已完成的扫描。
- RF2O 在 `ld06_grid:=true` 时接受两种角度顺序。原始 `/odom/laser` 沿用对应的 `/scan` 时间戳。对齐节点和[在线融合](../ugv_localization/README.md)分别读取原始话题，各自对首束时间加一次 `laser_offset_ms`。该值描述激光运动与底盘航向的最佳时间对齐，不能用消息接收延迟直接代替。两个节点可独立开关，使用 `align_odom:=false` 或 `use_fusion:=false`。

### 复测步骤

在 Jetson 上用两个终端进入 `~/UGV_Rover/ros2_ws`。首次部署用 `./scripts/build_odom.sh` 构建。若手工构建，先从仓库根目录执行 `git submodule update --init --recursive`，再编译 `ldlidar_stl_ros2`、`rf2o_laser_odometry`、`ugv_bringup`、`ugv_odom` 和 `ugv_localization`。

终端一运行 `./scripts/run.sh`。停车等待初始化语音，保持双目与雷达无遮挡。终端二按顺序录两组，每组首尾静止 5–8 秒。停稳后用 Ctrl+C 结束当前录制，等待写盘完成。两组结束后再关闭终端一的启动程序。

| 终端二命令 | 动作和用途 |
| --- | --- |
| `./scripts/record.sh ld_clock_01` | 原地左转 2–3 秒、停 2 秒、右转 2–3 秒、停 2 秒。交替 5–6 轮，穿插两档转速。用于拟合。 |
| `./scripts/record.sh ld_drive_01` | 正常行驶 45–60 秒，连续走 S 弯或 8 字，中间两次减速、停车、再起步。用于独立复核，终点自由。 |

### 离线检查

从同一工作区执行。只能读取未压缩的 SQLite3 录包，无需启动机器人。

```bash
source install/setup.bash
bags=("${UGV_DATA_DIR:-../data}"/drive_tests/*-ld_{clock,drive}_01)
python3 src/ugv_odom/tools/estimate_rf2o_offset.py --combine "${bags[@]}"
for bag in "${bags[@]}"; do
    python3 src/ugv_odom/tools/check_timing.py "$bag" --require-aligned
done
```

`--combine` 先分别检查同一台车的各个新时钟录包。所有录包单独通过后，再合并有效区间计算总偏移。不会跨包计算运动增量。请勿混用不同车辆、固件或驱动版本。

拟合工具只使用 `/odom/raw`、`/odom/laser` 和 `/scan`。它按相同时间区间比较航向增量，在 ±200 ms 范围内搜索，忽略缺帧和底盘断流区间。通过转速变化约束时间差，静止或长时间匀速旋转不足以估计偏移。

- `offset_ms` 是应加到原始 RF2O 时间戳上的总量。检查 `clock=first_ray`、`matched`、`scan_gaps_over_150ms` 和 `warnings`。两秒分块重采样得到的 `block_range_ms` 只反映样本不确定性。旧时钟、转向样本不足或解不稳定会返回非零状态。
- 用第一组的拟合值作为 `--reference-ms` 复核第二组的 `reference_excited_mae_deg`。结合两组解的范围和相对默认值的改善决定是否修改配置。三路精确配对率还受 VINS 是否健康影响，不能独立证明补偿正确。

### 2026-12-28 车载复测

本车采用 **首束时间 +80 ms**，旧发布时钟保留 −75 ms。两者均相对于 `/odom/raw`。切换底盘时间源或传感器后应复测。原始 `/scan` 和 `/odom/laser` 不加偏移。

| 录包 | 有效区间 | 含明显转速变化 | 拟合 | 不补偿时的平均差 | +80 ms 的平均差 |
| --- | ---: | ---: | ---: | ---: | ---: |
| `20261228-103811-ld_clock_01` | 2,041 | 632 | +78 ms | 0.441° | 0.129° |
| `20261228-104209-ld_drive_01` | 1,583 | 523 | +83 ms | 0.413° | 0.104° |
| 联合 | 3,624 | 1,155 | +80 ms | 0.428° | 0.118° |

平均差指转速明显变化时，RF2O 与底盘在相同区间内的航向增量平均绝对差。联合拟合的两秒分块重采样 95% 范围为 +78 至 +82 ms。两包未见超过 150 ms 的激光间隔。转停组开头有 6 个 RF2O 样本缺少同帧扫描，均在运动前，已排除。

两包的三路精确配对率为 90.6% 和 95.5%。转停组未达到 95% 检查门限。缺少配对的 193 次中，174 次缺少足够近的视觉预测，另外 19 次在录制开始的前两秒。行驶组 72 次均缺少视觉预测区间。可用原始雷达和底盘独立复核时间差，保留视觉健康消息诊断重置。

此前四分钟静止测试中，RF2O 航向变化约 −9.9°，新旧程序重放相同扫描得到相同的位姿。固定时差不能消除这类漂移。评估行驶轨迹时用实测首尾配准或外部参考，避免假定终点与起点重合。
