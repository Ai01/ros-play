#!/usr/bin/env bash
# =============================================================
# 一键安装脚本：Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic
# 用法：chmod +x install.sh && ./install.sh
# 说明：需要 sudo 密码。安装完成后按 README 编译并启动仿真。
# =============================================================
set -e

echo ">>> [1/5] 更新软件源并安装基础依赖"
sudo apt update
sudo apt install -y \
    locales \
    software-properties-common \
    curl \
    gnupg \
    lsb-release

echo ">>> [2/5] 配置 ROS 2 软件源"
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | \
    sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

echo ">>> [3/5] 安装 ROS 2 Jazzy Desktop（含 RViz、TF 等）"
sudo apt update
sudo apt install -y ros-jazzy-desktop

echo ">>> [4/5] 安装 Gazebo Sim（通过 ROS Jazzy vendor 包）与 ROS-GZ 桥接"
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-ros-gz-sim ros-jazzy-xacro python3-colcon-common-extensions

echo ">>> [5/5] 添加环境配置到 ~/.bashrc（若尚未添加）"
grep -q "source /opt/ros/jazzy/setup.bash" ~/.bashrc || \
    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
grep -q "source /usr/share/gazebo/setup.sh" ~/.bashrc 2>/dev/null || true
grep -q "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" ~/.bashrc || \
    echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> ~/.bashrc

echo ""
echo "安装完成！请执行："
echo "  source ~/.bashrc"
echo "  cd $(pwd) && colcon build --symlink-install"
echo "  source install/setup.bash"
echo "  ros2 launch robot_bringup sim_bringup.launch.py"
