# UGV Rover 前置 OAK-D Lite

Jetson 上使用 ROS 2 Humble 的 depthai_ros_driver 2.12.2。已克隆的 depthai-ros 是 2.11.2。以下构建只选择车载包，避免混用两套驱动。LD06 的 ldlidar_stl_ros2 已在本车安装。

```bash
cd ~/UGV_Rover/ros2_ws
export UGV_DATA_DIR="$HOME/UGV_Rover/data"
# 首次部署时执行 sudo bash src/ugv_oak/scripts/setup_device.sh
source /opt/ros/humble/setup.bash
colcon build --base-paths src/ugv_oak src/ugv_bringup --packages-select ugv_oak ugv_bringup
source install/setup.bash
ros2 launch ugv_oak oak_d_lite.launch.py
```

## 2026-12-26 离线标定入口

前置相机 1944301041C9067E00 可用 `ros2 launch ugv_bringup oak_calibrated.launch.py` 启动已标定的 RGB、雷达和整车 TF，默认关闭底盘。见[离线标定报告](config/1944301041C9067E00/REPORT.md)。下文的 rgb_candidate.yaml 和 board_ld06.json 是较早的初测结果，仅供对照。

## 运行与检查

以下命令分别用于独立检查、联合采集和验证候选参数。每次只启动一套驱动。整车 launch 默认启动底盘，标定时保留 `use_base:=false`。不使用相机时可传 `use_oak:=false`。

```bash
# 独立相机启动后，另开一个已加载工作区的终端
ros2 run ugv_oak check_oak.py
# LD06、相机、整车 TF，采用原始 URDF 和出厂参数
ros2 launch ugv_bringup bringup.launch.py use_base:=false
# 仅在本车验证 640x360 候选值
ros2 launch ugv_bringup bringup.launch.py use_base:=false \
  oak_extrinsics:=$UGV_DATA_DIR/oak_calibration/board_ld06.json \
  oak_rgb_url:=file://$UGV_DATA_DIR/oak_calibration/rgb_candidate.yaml
```

退出前在另一终端执行 `ros2 service call /oak/stop_camera std_srvs/srv/Trigger '{}'`，等返回成功后再按 Ctrl+C。直接关闭曾触发组件超时崩溃。

- RGB 和对齐深度分别为 `/oak/rgb/image_raw` 与 `/oak/stereo/image_raw`，640×360，深度为 16UC1 毫米。远程预览可订阅 `/oak/rgb/image_raw/compressed`。
- 左右校正图为 `/oak/left/image_rect` 和 `/oak/right/image_rect`，640×400。USB 2.0 下并发订阅四路可能掉帧。
- `base_link → 3d_camera_link → oak` 为固定安装。设备标定提供光学坐标系。相机 IMU 未启用，默认零位 IMU TF 缺少标定依据。
- RGB 候选文件仅更改 RGB CameraInfo。深度仍使用原厂投影。用各自的 CameraInfo 反投影，未验证像素级配准前不要直接混用两套内参。

## 复现标定

使用默认参数和静止车体。先在多个有纹理且可见地面的场景分别运行 `ros2 run ugv_oak capture_ld06.py`。随后让棋盘底边着地，交替改变左右朝向和摆放位置。每个姿态停留数秒，确保 LD06 扫到板面。

```bash
cd ~/UGV_Rover/ros2_ws
export UGV_DATA_DIR="$HOME/UGV_Rover/data"
export OPENBLAS_NUM_THREADS=1
U=src/ugv_bringup/urdf/ugv_rover.urdf
D=$UGV_DATA_DIR/oak_calibration
ros2 run ugv_oak record_board.py --size 11x8 --square 0.02 --seconds 60
# 本次使用三个场景，不重复计入同一墙角的两次采样
ros2 run ugv_oak fit_ld06.py --urdf "$U" "$D"/view-20261226-17{1445,1715,1933}.npz > "$D/floor_check.json"
ros2 run ugv_oak fit_board.py --urdf "$U" --floor-fit "$D/floor_check.json" \
  --rgb-yaml "$D/rgb_check.yaml" "$D"/board/board-*.npz > "$D/board_check.json"
```

重采时选择同一安装状态、同一分辨率和同一块标定板的文件。检查输出是否有完整位姿和留出误差。工具仅保存文件，不写相机 EEPROM。

## 2026-12-26 初测

假定 LD06 外参和 base_link 离地高度准确。地面提供高度、横滚和俯仰。自然场景配准的水平位置在不同视角下不稳定，最终的水平位姿采用棋盘平面约束。五个姿态仅联合拟合焦距比例，主点、畸变和像素长宽比保持原值。四个接近竖直的姿态进入雷达拟合。留出每个姿态重估焦距和水平位姿，点到板面的 RMS 为 2.5–5.2 mm。该数值不能代表六自由度外参的绝对精度。侧向位置跨次约有 14 mm 变化，偏航角跨度约 1.2°。

候选 `base_link → oak` 平移为 (0.08020, 0.01911, 0.04280) m，RPY 为 (0.00781, 0.03940, 0.00926) rad。完整数据保存在 `~/UGV_Rover/data/oak_calibration`，原厂备份为 `1944301041C9067E00/eeprom.json`。需补充不同距离和画面边缘的棋盘姿态，验证自动对焦、主点、畸变及深度配准后再考虑设为默认值。
