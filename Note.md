# 开发笔记——Waveshare UGV with Jetson Orin Nano Super
## 1. Jetson Orin Nano Super开发板基础配置
刚拿到这个开发板，我们首先需要一些配置，才能在上面编写程序。
## 1.0 刷系统
一般而言，厂商会在出场时已经帮我们烧录好系统，可以直接使用。目前Jetson支持的系统最新是Ubuntu22.04。
## 1.1 连接到电脑
刚开始时，Jetson没有配网，无法SSH到它做更多操作。但是，Jetson上的Type-C口可以作为终端串口。将其连接至电脑后，使用mobaxterm等串口工具连接到对应的COM口，波特率115200，即可进入Jetson的终端。
## 1.2 配置网络
使用nmcli命令配置网络连接：
```bash
nmcli general status # 查看网络状态
nmcli device wifi list # 列出可用的WiFi网络
nmcli device wifi connect "SSID名称" password "密码" # 连接到指定WiFi网络
hostname -I # 查看当前IP地址
```
获得了IP后，就可以通过SSH连接到Jetson了。
## 1.3 更改密码
初始密码通常是默认的，为了安全起见，建议更改密码：
```bash
passwd # 按提示输入当前密码和新密码
sudo usermod -l 新用户名 旧用户名 # 更改用户名
```
## 1.4 基本工具下载
在SSH中新开中端，安装常用工具：
```bash
sudo apt update # 更新软件包列表
sudo apt upgrade # 升级已安装的软件包
# 安装git工具，文本编辑器和终端复用器
sudo apt install \ 
    git \ 
    vim \ 
    tmux
# 安装tailscale内网穿刺工具。这样Jetson就会有固定IP，而且可以跨局域网连接
curl -fsSL https://tailscale.com/install.sh | sh
sudo tailscale up
# 按装ros2，docker等开发工具
wget http://fishros.com/install -O fishros && . fishros # 使用fishros脚本一键安装
```
## 2. UGV开发
基础资料参见[https://www.waveshare.net/wiki/UGV_Rover_Jetson_Orin_ROS2](url)
## 3. 实时数据查看
```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```
## 4. 基础功能使用
### 1. 底盘节点（启动底盘控制，odom、imu反馈）
```bash
ros2 launch ugv_bringup bringup.launch.py
```
### 2. cartographer建图
```bash
ros2 launch ugv_slam ugv_cartographer.launch.py
```
### 3. Nav2 导航

在 `~/UGV_Rover/ros2_ws` 分终端启动。先关闭建图，Foxglove 另启。不要同时运行两套定位。

```bash
# 终端 1
./scripts/run.sh
# 终端 2，下面两条 launch 二选一
source install/setup.bash
ros2 launch ugv_nav nav2_amcl.launch.py
ros2 launch ugv_nav nav2_cartographer.launch.py
```

默认使用 `src/ugv_nav/map/home/`。启动时先发布静态 `map → map_grid_origin`。
在 Foxglove 3D 面板启用 `/map` 和 TF，**Display frame** 选 `map`。停车后使用
**Publish 2D pose estimate** 发布 `/initialpose`（PoseWithCovarianceStamped）。
确认激光与地图对齐、导航已激活，再发布 `/goal_pose`（PoseStamped）。[详细步骤](README.md#在已有地图上导航)。
