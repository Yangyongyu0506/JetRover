# OAK-D Lite 双目惯性里程计恢复

## 运行与接口

`oak_vins.launch.py` 默认启用 `mode:=vio`。初次上电请保持静止，让相机看到有纹理的物体，等 `/vins/health` 报告 `state=tracking` 后再移动。使用已启动的 OAK 驱动时加 `camera:=false`。VINS 只接收 OAK 的校正双目和 IMU，没有轮速、激光里程计或全局位姿输入。

- `motion_recovery:=false` 可关闭运动重获，保留静止初始化和短时暂停。
- `oak_rectified:=false` 可关闭 OAK 专用的局部对比度增强、左右匹配过滤、加计偏置软约束和零速软约束。该增强只用于本车 640×400 校正双目，要求左减右视差在 1–180 px，竖直差不超过 1.5 px。`config/vio.yaml` 使用 160 个角点上限及 14 px 最小间距。
- `/vins/odometry` 为图像时刻优化解，`/vins/imu_propagate` 为 IMU 时刻预测。两者共用 `vins_world → vins_body`，后者代表 OAK 的 IMU。比较车体位移前请应用安装外参。视觉事件的健康时间 `stamp` 为图像时间加 `td`，IMU 触发的事件用故障检测时的 IMU 时间。时间戳非法或倒退时沿用最近有效值。
- `/vins/health` 采用 JSON 字符串，`current_inliers` 统计延续到当前帧、深度为正、平均重投影误差和本帧各观测重投影误差均合格的轨迹。运动初始化只计双目内点，跟踪时有历史深度的左图轨迹也可计入，每帧仍须通过独立双目匹配数检查。`motion_bootstrap` 表示正在验证运动候选。只有 `tracking` 可用于融合。遇到 `waiting`、`reset` 或输出超时应暂停更新。重置事件属于结束的 `epoch`，新一代会建立新局部原点。禁止跨代做差或将等待期当成零速。

## 保护与重获

1. 冷启动要求连续的 IMU 静止窗、至少 15 对双目点、连续三帧每帧至少 12 个重复匹配，且每帧至少 75% 的重复点光流足够小。静止陀螺均值提供软约束。默认 OAK 模式下，运行中连续三帧同时满足低光流、至少 12 个近景静止双目点与低惯性激励才施加零速软约束。
2. 视觉弱或优化解与 IMU 预积分显著不符时暂停发布。跟踪时在世界坐标系比较上次优化解经 IMU 推算的位置、速度与本次优化解。发生暂停后改用暂停前的位姿、速度检查连续性。`weak_tracks` 也包括视觉残差看似正常但运动不一致的情况。单帧异常可在下一帧恢复，连续弱帧需重新通过三次检查。弱跟踪超过 0.6 s 或连续三帧几乎无约束会重置。预测最长外推 0.25 s，视觉优化间隔超过 1 s 会触发超时。
3. 视觉失锁后只保留合格的重力方向和陀螺偏置先验。先验有效期为 12 s，有可信静止陀螺校准时延至 20 s。IMU 故障会废弃先验。满足低动态条件才允许用双目三维点、PnP RANSAC 和陀螺旋转一致性重建初值。运动候选从快速转弯过渡至低角速时会重新取窗，避免停车后沿用转弯估计。OAK 的加计偏置设有独立软约束，运动候选还须满足偏置范数不超过 0.65 m/s²。新解须连续通过八次跟踪、速度、倾角和偏置检查。未发布的运动候选因视觉或一致性检查失败时继续等待，不重复改变坐标原点。

## Jetson 离线回归

在已构建相机模型的 ROS 2 Humble 工作区执行。故障注入使用独立命名空间和本机域 85。两个命令分别检验 IMU 异常、丢包、遮挡，以及旋转中 102.7–103.6 s 黑屏后的运动重获。

```bash
cd ~/UGV_Rover/ros2_ws
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=84 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --executor sequential --packages-select vins ugv_vins \
  --cmake-args -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG' \
  -DOpenCV_DIR=/usr/local/lib/cmake/opencv4
source install/setup.bash
colcon test --packages-select vins --return-code-on-test-failure
python3 src/ugv_vins/tools/test_recovery.py ../data/drive_tests/20261227-223043-timing_01
python3 src/ugv_vins/tools/test_recovery.py --motion ../data/drive_tests/20261227-231219-vins_reliability_01
python3 scripts/replay_vins.py ../data/drive_tests/20261227-231219-vins_reliability_01 \
  --output ../data/recovery_replay --domain 84
```

全量回放请指定新的输出目录。分别检查启动延迟、每代发布间隔、速度峰值、遮挡次数与重获时间。纯转弯可能存在短时侧向漂移，跟踪正常也不能保证位移无偏。请在同一代内用独立参考比较增量。

## 已验证的离线结果

Jetson 上 35 个单元测试以及静止和旋转故障注入通过。以 1 倍速回放上述 439.4 s 可靠性包，输入 10,844 对双目和 87,850 条 IMU，首次优化解位于 8.379 s。5,412 条健康消息中 4,552 条为跟踪，逐帧对应 4,552 条优化里程计。14 次短暂停在原坐标系内恢复，9 次失跟重置。两次真实遮挡各触发一次重置。

- 优化和预测速度峰值分别为 0.262、0.295 m/s。351.278 s 的异常解虽然保留 75 条内点轨迹，仍因运动不符被拦截，下一帧恢复。
- 101.9–146.3 s 原地转向的有效健康帧占 36.5%，151–213.32 s 带速转向为 86.6%。102.5–103.5 s 的车体侧移估计约 59 mm，同期激光与双目配准仅为毫米量级。侧移误差仍影响该段，融合时需独立核对平移和转角。
- 复测时请保留源数据、配置、`results/`、`memory.csv` 和 `run.log`，分别比较同一代内的位姿增量和恢复时刻。帧相位和负载会引起差异。

## 恢复边界

在相同数据的混合转向路段注入 5 s 双目黑屏，可复核运动重获的代价。

```bash
python3 scripts/replay_vins.py ../data/drive_tests/20261227-231219-vins_reliability_01 \
  --start 335 --end 425 --blackout 365 370 --domain 84 --output ../data/recovery_mask
```

这次回放在 370 s 复明，381.69 s 才重新发布，首次速度约 0.19 m/s。期间拒绝了双目内点不足、转弯结束及加计偏置过大的候选。连续变向可能延迟恢复，先验过期后需等待静止窗。
