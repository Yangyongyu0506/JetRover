# 车载里程计融合

## 在线运行

在 Jetson 上从 `~/UGV_Rover/ros2_ws` 执行 `./scripts/run.sh`。三路启动默认包含 `online_fusion`，无需再起第二份。融合节点只订阅传感器结果与静态 TF，不发布 TF 或控制指令。独立的 [odom_interface](../ugv_odom/README.md) 同时发布 `/odom` 和 `odom → base_footprint`，默认选择底盘。使用 `./scripts/run.sh odom_source:=fused` 可让导航使用融合位姿。

| 话题 | 行为 |
| --- | --- |
| `/odom/raw` | 每条有效反馈产生一个同时间戳输出。首次沿用当前底盘位姿。断流不外推，超过 350 ms 或底盘跳变时保持上一融合位置并重新取参考。 |
| `/scan`、`/odom/laser` | 只接收匹配扫描的 RF2O 结果。按首个有效扫描的方向选择首束 +80 ms 或旧版 −75 ms，拒绝方向冲突的扫描。 |
| `/vins/health`、`/vins/odometry` | 同帧健康状态为 `tracking` 才接受优化解，时间加 15 ms。重置后清除旧参考。缺少健康话题时不使用视觉。 |
| `/tf_static` | 要求 `base_footprint → base_link` 以及从 `base_link` 到对应传感器的外参。外参改变时清除相应参考。 |
| `/odom/fused` | `nav_msgs/Odometry`，坐标为 `odom → base_footprint`。融合平面位姿，瞬时速度与两组协方差沿用底盘。协方差仅为工程先验，未经融合误差标定。 |
| `/odom/fusion_status` | 5 Hz 的 `std_msgs/String` JSON 快照。每路报告最近决策、测量年龄、累计校正次数和最近增益。 |

节点不消费 `/odom/aligned/*`、`/vins/imu_propagate` 或原始 IMU，避免重复补偿和重复计权。在线只保留自适应轨迹及有限历史。运行中底盘断流或辅助源过期时，诊断中的相应增益归零。ROS 时钟回退后重新初始化，`clock_resets` 加一。

`gain` 顺序为车体纵向、横向、航向。两路采样区间不同，不能直接把快照中的增益相加来推算某一帧的底盘权重。`sensor_q` 反映传感器支持度，`quality` 是经时效、残差、恢复衰减后的评分，实际采用量以 `gain` 为准。`anchor` 表示建立增量参考，`quiet` 或 `stationary_hold` 表示静止抑制，`missing_quality` 表示同帧扫描或健康消息未及时到达。运动时检查 `updates` 是否增长。诊断按周期采样，不能用快照行数替代累计次数。

启动参数 `fusion_config` 和 `oak_rectified_json` 分别覆盖默认的 `config/adaptive.yaml` 和相机标定 `rectified.json`。融合与 VINS 共用 `vins_config` 目录的 `vio.yaml`。三路启动的 `laser_offset_ms` 覆盖首束补偿。修改安装位置后同时更新 `oak_extrinsics`。在默认底盘模式下可用 `use_fusion:=false` 关闭融合。

## 验证与回放

`./scripts/record.sh fusion_drive_01` 录制后，加载工作区并执行 `python3 scripts/check_fusion.py ../data/drive_tests/*-fusion_drive_01`。检查原始与融合时间戳重合率（至少 99%）、递增性、有限位姿、速度一致性、录制年龄 P99（不超过 250 ms）和诊断计数。录包器可独立丢帧，检查通过不代表定位精度达标。

只验证融合时，在两个终端加载 `source install/setup.bash` 并设置相同且空闲的 `export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1`。不启动底盘。只回放下列六个输入，原始录包可能含遥控指令。

```bash
# 终端一
ros2 run ugv_localization online_fusion --ros-args -p use_sim_time:=true
# 终端二
ros2 bag play ../data/drive_tests/20261228-104209-ld_drive_01 --clock 200 \
  --topics /tf_static /odom/raw /odom/laser /scan /vins/odometry /vins/health
```

## 离线评估

`adaptive_fusion` 和 `offline_fusion` 读取未压缩的 ROS 2 SQLite3 录包，不建立 ROS 节点。离线轨迹以起始车体为原点。与在线对比时需先统一起点与朝向。旧录包完全没有视觉健康话题时，离线对照仍可使用 0.5 先验，在线模式始终要求同帧健康消息。

## 按到达顺序做自适应融合

在 Jetson 的 `ros2_ws` 目录运行。下列命令从源码加载融合模块，依赖已安装的 ROS 环境和本车 `ugv_oak`、`ugv_vins` 标定。每次使用新输出目录。构建并加载本包后也可使用 `ros2 run ugv_localization adaptive_fusion`。

```bash
source install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/src/ugv_localization:${PYTHONPATH:-}"
cfg=src/ugv_localization/config/adaptive.yaml
drive=../data/drive_tests
bag="$drive/20261227-231219-vins_reliability_01"
out=$(mktemp -d ../data/fusion-XXXXXX)
python3 -m ugv_localization.adaptive --config "$cfg" --output "$out/current" \
  "$bag" "$drive"/20261227-205*-fused* "$drive"/*timing_01 "$drive"/*yaw_pi_on_01
python3 -m ugv_localization.offline --output "$out/legacy" "$drive"/20261227-205*-fused*
python3 scripts/evaluate_adaptive.py "$out/current" --legacy "$out/legacy"
python3 scripts/stress_adaptive.py --seeds 5 --check-live --output "$out/stress.csv"
python3 -m pytest -q src/ugv_localization/test
```

### 对照模型

| 列前缀 | 含义 |
| --- | --- |
| `base` | 仅底盘，保留底盘内置 IMU 估计 |
| `fixed` | 底盘和两路辅助源，使用相同时间处理及硬门控，保留固定增益 |
| `laser_only`、`vins_only` | 底盘加一路动态评分的辅助源 |
| `scored` | 底盘加两路独立评分，未加三方一致性与持续静止判断 |
| `adaptive` | 加入三方一致性与持续静止判断的最终方案 |
| `legacy_ekf` | 可选的原离线 EKF，在共同时间段内单独评估 |

### 时间、坐标和增量

每条有效 `/odom/raw` 驱动一次预测和输出。消息按 SQLite 接收时间排序，同一时间按记录序号排序。雷达和视觉不相互等待。两种离线程序均按每个录包中 `base_lidar_link` 的 `/scan` 选择 RF2O 补偿。新版负角增量按首束时间加 `first_ray_laser_ms`（本车实测 +80 ms）。旧版正角增量沿用 `offset_ms.laser`（−75 ms）。缺少扫描时沿用旧配置并在诊断中标记 `unobserved`，混合两种扫描顺序时停止处理该包。VINS 优化解使用 +15 ms。这里使用 `/vins/odometry`，不重复计入高频预测或原始 IMU。其他相机可传入 `--rectified` 与 `--settings`。静态 TF 与外参必须在相应观测使用前可用。

每路增量均在 `base_footprint` 的区间中点方向表达。只在同一代次内相减，不直接混合绝对坐标。对延迟到达的观测，先从已收到的底盘历史插值得到相同时间区间的运动，再将辅助与底盘的增量差乘以逐轴增益，按时间重叠比例分摊到最近约 0.65 秒的底盘增量中。重积分到当前时刻，修正结果在之后的底盘输出生效。已写出的行不会改动。该方法是有限历史的增量互补融合，不提供 EKF 协方差。若底盘断流，程序不外推新的高频输出。

### 质量与降级

- 对齐后年龄达到 250 ms、时间倒退、错误坐标系、超过速度或增量门限的样本不参与校正。间隔超过 350 ms 时重新取参考。每次重新取参考后的增益在 0.5 秒内逐渐恢复。
- VINS 需要同帧 `/vins/health` 为 `tracking`，按 `td` 补偿健康消息和图像时钟差。等待、重置及代次改变均清除视觉参考。按跟踪点、双目匹配、当帧内点数、剔除率、重投影误差和偏置取最弱项。旧包未提供 `current_inliers` 时跳过该项，缺少整个健康话题时使用 0.5 先验。声明了话题但缺少对应帧时不使用该观测。同帧匹配容差为 2 ms，辅助位姿最多等 25 ms，不阻塞底盘。
- RF2O 匹配同帧 `/scan`，使用有效回波、角覆盖、局部法向分布和按底盘运动补偿后的双向点云重叠。几何滤波前另统计车头 ±60° 原始光束。连续的 10° 分区中若至少 65% 光束为有效且近于 0.30 m，结合覆盖比例、连片宽度与距离降权。大片无效回波单独评分。近场项下限 0.20，狭窄自遮挡或单个近障碍不触发整路禁用。此判断不能替代避障。
- 每路先按质量、时效和与底盘运动的残差独立缩放增益。两路高质量运动至少重叠 0.35 秒后，在最近 0.65 秒内分别比较平移与航向。两路一致且持续偏离底盘时提高对应增益。若其中一路单独偏离，抑制该分量。两路不同步、缺测或证据不足时退出一致性判断。每个分量两路最大份额之和不超过 1。
- 当底盘速度不超过 0.005 m/s 且角速度不超过 0.010 rad/s 持续 0.35 秒时，只有两路持续一致的运动证据才能校正相应分量。这可抑制静止遮挡引发的漂移，也可能漏掉轮速不变时被外力推动的真实运动。

参数见 `config/adaptive.yaml`。评分为可解释的工程假设，尚未做概率标定。

### 航向调节

`yaw_motion` 只改变在线和离线的 `adaptive` 分支。每路以观测区间内的底盘位移除以时长估算车速，倒车同样适用。低于 0.08 m/s 时，RF2O、VINS 的常规航向增益分别为 0.01、0.08。达到 0.18 m/s 且评分满分、转速稳定时，两路均为 0.16。中间线性过渡。三方一致性、冲突抑制、静止保护和峰值限制仍然生效。

比较区间前后半段的底盘角速度，同时检查辅助源与底盘的角速度差。两项取较大值，从 0.04 到 0.12 rad/s 逐渐取消增权。独立评分从 0.70 到 1 逐渐开放增权。低速时若 RF2O 和底盘同向，取两者较小的转角，最多追加 0.4% 补偿。只在激光区间应用一次，随车速、转速波动或质量下降而退出。该值来自本车顺逆整圈均少转的观测，属于工程参数。换车或更改底盘标定后需复核。将 `pivot_fraction` 设为 0 可单独关闭，删除整个 `yaw_motion` 可恢复原策略。

诊断和更新记录中的 `speed_m_s`、`yaw_support`、`yaw_scale` 分别为区间车速、增权支持度和常规航向倍率。`pivot_rad_s` 是另加的有符号角速度补偿，乘以观测时长得到实际追加转角。失效时以 `reason` 和实际 `gain` 为准。

复核 2026 年 12 月的十组录包时，分别使用原配置和新配置运行 `adaptive_fusion`，输出到同一目录下的 `before` 和 `after`。使用 12 月 31 日激光主参考生成 `yaw_fusion.html`。

```bash
python3 scripts/compare_yaw.py "$out" ../data/20261231-132812-fusion_drive_01-analysis/mapref.npz
```

### 输出与复算

每个包目录下的 `trajectory.csv` 包含校正后相对时间 `time_s`、接收时间 `receipt_s` 和六组轨迹，以米、展开弧度为单位。`updates.csv` 给出各次决策，`gain_x/y/yaw` 是最终实际增益。没有增益的记录不做校正。`quality` 和轨迹中的 `*_recent_q` 仅指独立评分和最近有效状态，不代表逐轴权重。`stationary_hold` 与 `suppressed` 均为零增益。`diagnostics.json` 记录输入、校正参数、异常和拒绝计数。

评估脚本输出 `corrections.csv` 与 `metrics.csv`。历史六组用 `scripts/fusion_endpoints_20261227.csv`，另将可靠性测试第 20–425 秒在 `scripts/fusion_reliability_reference.csv` 中单列。两类参考为首尾扫描配准和双目 PnP，来自同一组传感器，无法代替外部真值。各段按首末一秒的中位位姿比较并保留完整圈数，不假定车辆回到起点。未提供参考的包保留空误差列。压力脚本的合成轨迹误差与实车端点偏差应分开解读。

使用新版 VINS 重算的结果包时，沿用上面的环境和变量。替换包必须同时含优化解和健康消息，保留原始传感器时间戳。请将 `vio` 设置为本次重算的结果目录。

```bash
vio=../data/recovery_replay/results
# 仅用于 scripts/replay_vins.py 写回原包时钟的结果
python3 -m ugv_localization.adaptive --config "$cfg" "$bag" \
  --recomputed-vins "$vio" --replay-receipts --output "$out/mapped"
python3 scripts/evaluate_adaptive.py "$out/mapped"
for ms in 120 160 220 300; do
  python3 -m ugv_localization.adaptive --config "$cfg" "$bag" \
    --recomputed-vins "$vio" --assumed-delay-ms "$ms" --output "$out/replay$ms"
  python3 scripts/evaluate_adaptive.py "$out/replay$ms"
done
```

`--replay-receipts` 使用 `scripts/replay_vins.py` 将原速回放的实际接收时刻映射到原包时钟，反映本次离线回放的计算负载。普通第二次录包的墙钟与原包不同，需改用 `--assumed-delay-ms`。四档延迟从每帧图像时刻算起，保持重算记录的先后顺序。扣除 15 ms 的测量时钟补偿后，220 ms 进入降权区间，300 ms 触发过期拒绝。只有同帧健康和位姿都到达才允许修正。两类结果都不能直接代表实机全负载延迟。

## 原离线 EKF

从 ROS 2 Humble 未压缩的 SQLite3 录包读取三路里程计和 `/tf_static`。不建立 ROS 节点，不发布速度、TF 或其他消息。程序每个包独立重置，比较以下三条轨迹。

| CSV 前缀 | 数据源 |
| --- | --- |
| `base` | 原始 `/odom/raw`，已经包含底盘陀螺仪 |
| `dual` | 底盘 + `/odom/laser` |
| `triple` | 底盘 + RF2O + `/vins/odometry` |

### 在 Jetson 上运行

先构建 `ugv_oak`、`ugv_vins` 并保留对应的标定文件。在 `ros2_ws` 目录执行以下命令。每次运行使用新输出目录，避免混合两轮结果。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select ugv_localization
source install/setup.bash
export OPENBLAS_NUM_THREADS=1
bags=(../data/drive_tests/20261227-20*-fused_*)
ros2 run ugv_localization offline_fusion "${bags[@]}" --output ../data/fusion_default
ros2 run ugv_localization offline_fusion "${bags[@]}" --no-offsets --output ../data/fusion_zero
ros2 run ugv_localization offline_fusion "${bags[@]}" --base-yaw-only --output ../data/fusion_base_yaw
colcon test --packages-select ugv_localization --python-testing pytest
colcon test-result --verbose
```

可通过 `--config` 指定另一份 YAML。默认 `config/offline.yaml` 直接把偏移量加到消息头时间上。RF2O 按上述扫描顺序选择偏移，`--no-offsets` 会同时关闭两种激光补偿与视觉补偿。实际生效值见 `diagnostics.json` 中的 `config.laser_header` 和 `config.offset_ms`。新驱动的实车复测步骤见 [ugv_odom](../ugv_odom/README.md)。换相机或标定时请同时指定 `--rectified /path/to/rectified.json --settings /path/to/settings.yaml`，以后者中的 `body_T_cam0` 和包内 TF 复原 VINS 至底盘外参。

### 算法与输出

二维 EKF 状态为平面位置、展开航向、车体系纵横速度和航向角速度。速度按随机游走建模。各传感器先转到 `base_footprint`，用相邻位姿和真实时间差估算车体系速度。每个观测区间只在中点更新一次，因此本方法使用后一帧信息，适用于离线测试。底盘横向速度软约束为零。VINS 只提供平面线速度。默认同时观测底盘与 RF2O 航向角速度。传入 `--base-yaw-only` 后，双源和三源模型均只使用底盘角速度。RF2O 继续提供平面线速度，其位姿朝向仍用于坐标转换和异常跳变检测。不再融合任何原始 IMU，也不直接采用零协方差。噪声参数均为待验证的假设。

在 `--base-yaw-only` 对照中，每个有效底盘区间的航向增量直接用于该区间的位姿预测，区间内按时间线性分摊，避免采样抖动和二次滤波改变转角。被拒绝的区间保持航向不变。此模式用于检验保留底盘航向时平移估计的变化。

每个录包子目录生成以下文件。

- `trajectory.csv` 以每个有效底盘时刻采样。时间列为校正后的 `stamp_ns` 和相对录包起点的 `time_s`，其余列为三路轨迹各自的 `_x`、`_y`（米）、`_yaw`（展开弧度）。输入坐标各自独立，统一在起始车体坐标系比较。
- `diagnostics.json` 记录噪声配置、VINS 外参矩阵、每路有效时间范围、异常和时间间隙计数。比较各算法时宜截取 `common_start_s` 到 `common_end_s`，并在共同起点重新对齐。

按录包存储顺序跳过重复或倒退时间戳、错误坐标系和非有限位姿。过长的间隙和超过物理上限的跳变不产生速度观测。缺失任一路、时间不重叠或外参不可用时报告失败，继续处理其余录包并以非零退出码结束。不能把方形或 8 字的终点直接当成起点，应使用独立的首尾观测或外部真值评估。
