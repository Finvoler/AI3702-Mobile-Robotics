#!/bin/bash

# 脚本用于同时启动三个ROS launch文件，每个都在独立的终端中运行
# 每个命令前都会先source工作空间并设置TURTLEBOT3_MODEL

# 获取当前脚本所在目录（假设脚本在catkin工作空间根目录）
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

# 第一个命令：启动Gazebo仿真环境
gnome-terminal --tab --title="Gazebo" --command="bash -c 'source ${SCRIPT_DIR}/devel/setup.sh; export TURTLEBOT3_MODEL=waffle; roslaunch turtlebot3_gazebo turtlebot3_world_small_bringup.launch; exec bash'"

# 等待Gazebo完全启动
sleep 5

# 第二个命令：启动导航
gnome-terminal --tab --title="Navigation" --command="bash -c 'source ${SCRIPT_DIR}/devel/setup.sh; export TURTLEBOT3_MODEL=waffle; roslaunch turtlebot3_navigation turtlebot3_navigation.launch; exec bash'"

# 第三个命令：启动A*算法
gnome-terminal --tab --title="A* Algorithm" --command="bash -c 'source ${SCRIPT_DIR}/devel/setup.sh; export TURTLEBOT3_MODEL=waffle; roslaunch astar astarr.launch; exec bash'"

echo "所有启动文件已执行"
