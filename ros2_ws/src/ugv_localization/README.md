# 车载里程计离线融合

从 ROS 2 Humble 未压缩的 SQLite3 录包读取三路里程计和 `/tf_static`。不建立 ROS 节点，不发布速度、TF 或其他消息。程序每个包独立重置，比较以下三条轨迹。

| CSV 前缀 | 数据源 |
| --- | --- |
| `base` | 原始 `/odom/raw`，已经包含底盘陀螺仪 |
| `dual` | 底盘 + `/odom/laser` |
| `triple` | 底盘 + RF2O + `/vins/odometry` |

## 在 Jetson 上运行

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

可通过 `--config` 指定另一份 YAML。默认 `config/offline.yaml` 直接把偏移量加到消息头时间上。以底盘为参考，RF2O 提前 75 ms，VINS 推迟 15 ms。这是基于本车旧数据的运动相关性初值，不能代替传感器时钟标定。换相机或标定时请同时指定 `--rectified /path/to/rectified.json --settings /path/to/settings.yaml`，以后者中的 `body_T_cam0` 和包内 TF 复原 VINS 至底盘外参。

## 算法与输出

二维 EKF 状态为平面位置、展开航向、车体系纵横速度和航向角速度。速度按随机游走建模。各传感器先转到 `base_footprint`，用相邻位姿和真实时间差估算车体系速度。每个观测区间只在中点更新一次，因此本方法使用后一帧信息，适用于离线测试。底盘横向速度软约束为零。VINS 只提供平面线速度。默认同时观测底盘与 RF2O 航向角速度。传入 `--base-yaw-only` 后，双源和三源模型均只使用底盘角速度。RF2O 继续提供平面线速度，其位姿朝向仍用于坐标转换和异常跳变检测。不再融合任何原始 IMU，也不直接采用零协方差。噪声参数均为待验证的假设。

在 `--base-yaw-only` 对照中，每个有效底盘区间的航向增量直接用于该区间的位姿预测，区间内按时间线性分摊，避免采样抖动和二次滤波改变转角。被拒绝的区间保持航向不变。此模式用于检验保留底盘航向时平移估计的变化。

每个录包子目录生成以下文件。

- `trajectory.csv` 以每个有效底盘时刻采样。时间列为校正后的 `stamp_ns` 和相对录包起点的 `time_s`，其余列为三路轨迹各自的 `_x`、`_y`（米）、`_yaw`（展开弧度）。输入坐标各自独立，统一在起始车体坐标系比较。
- `diagnostics.json` 记录噪声配置、VINS 外参矩阵、每路有效时间范围、异常和时间间隙计数。比较各算法时宜截取 `common_start_s` 到 `common_end_s`，并在共同起点重新对齐。

按录包存储顺序跳过重复或倒退时间戳、错误坐标系和非有限位姿。过长的间隙和超过物理上限的跳变不产生速度观测。缺失任一路、时间不重叠或外参不可用时报告失败，继续处理其余录包并以非零退出码结束。不能把方形或 8 字的终点直接当成起点，应使用独立的首尾观测或外部真值评估。
