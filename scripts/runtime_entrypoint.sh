#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /root/plansys2_ws/install/setup.bash
source /root/ros2bdi_ws/install/setup.bash
exec "$@"
