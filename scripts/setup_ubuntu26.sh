#!/usr/bin/env bash
# Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty 依赖安装脚本。
# 需要 sudo 与网络；本脚本不会执行构建，只安装系统依赖。
set -euo pipefail

echo "[setup] 安装 ROS 2 Lyrical + Gazebo Jetty 及视觉/测试依赖"
sudo apt update
sudo apt install -y \
  ros-lyrical-ros-gz \
  ros-lyrical-ros-gz-bridge \
  ros-lyrical-ros-gz-sim \
  ros-lyrical-ros-gz-image \
  python3-opencv \
  python3-pytest

echo "[setup] 完成。请在当前终端执行："
echo "  source /opt/ros/lyrical/setup.bash"
echo "  scripts/build.sh"
echo "若使用非默认安装路径，可用 ROS_SETUP 环境变量覆盖 build.sh 的 ROS 环境。"
