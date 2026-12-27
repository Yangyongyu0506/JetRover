#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
exec timeout 15 ros2 service call /oak/stop_camera std_srvs/srv/Trigger '{}'
