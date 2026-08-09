#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""避障小车仿真一键启动。

启动内容：
  1. Gazebo Harmonic (gz_sim) 加载障碍物世界
  2. robot_state_publisher 发布机器人模型与关节 TF
  3. ros_gz_bridge 桥接 /cmd_vel、/odom、/scan、/tf、robot_description
  4. 延时生成小车实体（模型名 base_link，配合 pose->tf 桥）
  5. Python 避障节点 + C++ 电机控制节点
  6. RViz2 显示

用法：
  ros2 launch robot_bringup sim_bringup.launch.py
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
    LogInfo,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # ---------- 可覆盖参数 ----------
    spawn_delay = LaunchConfiguration('spawn_delay')

    # ---------- 路径 ----------
    pkg_description = FindPackageShare('robot_description')
    pkg_worlds = FindPackageShare('robot_worlds')
    pkg_bringup = FindPackageShare('robot_bringup')

    xacro_file = PathJoinSubstitution(
        [pkg_description, 'urdf', 'robot.urdf.xacro'])
    world_file = PathJoinSubstitution(
        [pkg_worlds, 'worlds', 'obstacle_world.sdf'])
    bridge_config = PathJoinSubstitution(
        [pkg_bringup, 'config', 'gz_bridge.yaml'])
    rviz_config = PathJoinSubstitution(
        [pkg_bringup, 'rviz', 'sim.rviz'])

    # 用 xacro 展开得到 robot_description
    robot_description = Command([
        FindExecutable(name='xacro'), ' ', xacro_file
    ])

    # ---------- 1. Gazebo Harmonic ----------
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']
            )
        ),
        launch_arguments={
            'gz_args': ['-r -v 4 ', world_file],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    # ---------- 2. 机器人状态发布 ----------
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    # ---------- 3. GZ <-> ROS 桥接 ----------
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen',
    )

    # ---------- 4. 生成小车（先展开 URDF，再延时注入） ----------
    # 先生成 URDF 文件（用 argv 直接调用，避免 bash 嵌套解析问题）
    gen_urdf = ExecuteProcess(
        cmd=[FindExecutable(name='xacro'), xacro_file,
             '-o', '/tmp/diff_robot.urdf'],
        output='screen',
    )
    spawn_robot = TimerAction(
        period=spawn_delay,
        actions=[
            LogInfo(msg='正在将小车实体注入仿真世界 ...'),
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create',
                     '-world', 'obstacle_world',
                     '-name', 'base_link',
                     '-file', '/tmp/diff_robot.urdf',
                     '-x', '0.0', '-y', '0.0', '-z', '0.1', '-Y', '0.0'],
                output='screen',
            ),
        ],
    )

    # ---------- 5. 虚拟激光 + 移动障碍 + 行为 + 控制节点 ----------
    # 虚拟激光：本机 gz Sensors 渲染初始化失败，改用 odom + 障碍物布局模拟 /scan
    # 障碍物坐标（初始值，会被 /obstacles/positions 动态覆盖）：[x, y, 半宽, 半长]
    virtual_laser = Node(
        package='robot_behavior_py',
        executable='virtual_laser_node',
        parameters=[{
            'frame_id': 'laser_link',
            'samples': 360,
            'max_range': 10.0,
            'min_range': 0.1,
            'update_rate': 10.0,
            'fov': 6.28318530718,
            'obstacles': '[[2.0,0.0,0.25,0.25],[3.2,-1.1,0.25,0.25],'
                         '[3.2,1.1,0.25,0.25],[4.6,0.4,0.25,0.25],'
                         '[5.8,-0.9,0.25,0.25],[0.0,7.5,7.5,0.1],'
                         '[0.0,-7.5,7.5,0.1],[7.5,0.0,0.1,7.5],'
                         '[-7.5,0.0,0.1,7.5]]',
        }],
        output='screen',
    )

    # 移动障碍物：正弦驱动 5 个滑台障碍左右往复 + 4 面墙（振幅 0）
    # 参数：[name, x, y, hx, hy, amp, period, phase]
    moving_obstacles = Node(
        package='robot_behavior_py',
        executable='moving_obstacle_node',
        parameters=[{
            'update_rate': 20.0,
            'obstacles': '[["obstacle_1",2.0,0.0,0.25,0.25,0.7,8.0,0.0],'
                         '["obstacle_2",3.2,-1.1,0.25,0.25,0.4,10.0,1.5708],'
                         '["obstacle_3",3.2,1.1,0.25,0.25,0.4,12.0,3.1416],'
                         '["obstacle_4",4.6,0.4,0.25,0.25,0.8,9.0,1.0472],'
                         '["obstacle_5",5.8,-0.9,0.25,0.25,0.6,11.0,2.0944],'
                         '["wall_north",0.0,7.5,7.5,0.1,0.0,10.0,0.0],'
                         '["wall_south",0.0,-7.5,7.5,0.1,0.0,10.0,0.0],'
                         '["wall_east",7.5,0.0,0.1,7.5,0.0,10.0,0.0],'
                         '["wall_west",-7.5,0.0,0.1,7.5,0.0,10.0,0.0]]',
        }],
        output='screen',
    )

    avoidance_node = Node(
        package='robot_behavior_py',
        executable='obstacle_avoidance_node',
        parameters=[{
            'linear_speed': 0.25,
            'turn_speed': 0.6,
            'safe_distance': 0.8,
            'danger_distance': 0.45,
            'min_turn_duration': 0.6,
        }],
        output='screen',
    )

    motor_controller = Node(
        package='robot_control_cpp',
        executable='motor_controller_node',
        output='screen',
    )

    # ---------- 6. RViz ----------
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('spawn_delay', default_value='8.0'),

        gz_sim,
        gen_urdf,
        state_publisher,
        bridge,
        spawn_robot,
        virtual_laser,
        moving_obstacles,
        avoidance_node,
        motor_controller,
        rviz,
    ])
