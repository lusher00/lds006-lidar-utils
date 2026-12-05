#!/bin/bash
# Install the SLAM bridge service on this Pi. Run as the service user, not sudo.
#
#   slam/install_slam.sh
#
# Needs ROS 2 Jazzy + slam_toolbox (see README, SLAM). Checks for them and
# says what is missing rather than installing ROS itself.
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_USER=$(whoami)
if [ "$EUID" -eq 0 ]; then echo "Run as a regular user, not sudo."; exit 1; fi

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo "ROS 2 Jazzy is not installed (/opt/ros/jazzy missing). See README, SLAM."
    exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if ! ros2 pkg prefix slam_toolbox >/dev/null 2>&1; then
    echo "Installing ros-jazzy-slam-toolbox…"
    sudo apt-get install -y ros-jazzy-slam-toolbox
fi

echo "Installing slam.service (user ${RUN_USER}, ${DIR})"
sed -e "s#^User=.*#User=${RUN_USER}#" \
    -e "s#/home/ubuntu/lds006-lidar-utils/slam#${DIR}#g" \
    "${DIR}/slam.service" | sudo tee /etc/systemd/system/slam.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable slam
sudo systemctl restart slam
sleep 2
systemctl --no-pager -l status slam | head -12
echo
curl -s localhost:${SLAM_HTTP_PORT:-8082}/status | head -c 400; echo
