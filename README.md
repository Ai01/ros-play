# 简单避障小车仿真（ROS 2 + RViz + Gazebo）

基于 **ROS 2 Jazzy + Gazebo Harmonic (gz-sim)** 的差速驱动小车，
在仿真中自主前进并绕开障碍物。**Python** 实现反应式避障决策，
**C++** 实现速度平滑 / 限幅 / 超时保护的电机控制。

## 架构

```
┌──────────────────────────┐  /odom (真实物理)   /cmd_vel (gz 差速插件)
│ Gazebo Harmonic          │◄────────────────────────────┐
│  diff_drive 小车(真实物理)│                             │
│  obstacle_world          │                             │
│  (5 个左右往复移动障碍)   │                             │
└─────────┬────────────────┘                             │
          │ odom (gz 桥)                                  │
          ▼                                               │
┌───────────────────────┐                                │
│ virtual_laser_node (Py)│                                │
│ odom+障碍物布局→/scan   │                               │
└───────────┬───────────┘                                │
            │ /scan (LaserScan)                          │
            ▼                                            │
┌──────────────────────┐   /cmd_vel_raw  ┌──────────────────────┐
│ Python obstacle_avoid│───▶ C++ motor_ctrl│(限幅/平滑/看门狗)    │
│ (三扇区反应式状态机)  │                 └──────────────────────┘
└──────────────────────┘
```

- 数据流：`virtual_laser(/odom+障碍布局) → /scan → Python 避障 → /cmd_vel_raw → C++ 平滑 → /cmd_vel → gz 差速插件`
- `robot_state_publisher` 发布机器人模型与关节 TF
- `ros_gz_bridge` 桥接 `/cmd_vel`、`/odom`、`/tf`（world→base_link）以及障碍物滑台指令 `/obstacle_N/cmd_pos`
- `moving_obstacle_node` 以正弦轨迹驱动 5 个障碍物左右往复运动，并发布实时位置 `/obstacles/positions` 供虚拟激光同步

## 功能包

| 包 | 类型 | 内容 |
|----|------|------|
| `robot_description` | ament_cmake | URDF/Xacro 小车模型 + gz-sim DiffDrive 插件 |
| `robot_worlds` | ament_cmake | `obstacle_world.sdf`：地面 + 5 个移动障碍（prismatic 滑台）+ 边界墙 |
| `robot_behavior_py` | ament_python | Python 避障节点 + `virtual_laser_node`（模拟激光）+ `moving_obstacle_node`（移动障碍） |
| `robot_control_cpp` | ament_cmake | C++ 电机控制节点（斜坡限速、超时停车） |
| `robot_bringup` | ament_python | 一键 launch + gz_bridge.yaml + RViz 配置 |

## 环境安装

Ubuntu 24.04：

```bash
chmod +x install.sh
./install.sh          # 会请求 sudo 密码，安装 Jazzy + Gazebo Harmonic
source ~/.bashrc
```

## 编译与运行

```bash
cd /home/bhh/Desktop/ros/gazebo
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup sim_bringup.launch.py
```

预期效果：
1. Gazebo 窗口出现障碍物世界，数秒后小车落入地面。
2. RViz 显示小车模型、激光点云与 TF。
3. 小车向前行驶，遇到障碍物自动转向绕行，持续运行不卡死。

## 已知限制（本机渲染环境）

本机为 NVIDIA GB10（DGX Spark, aarch64）。实测 Gazebo Harmonic 的 **Sensors 系统**
渲染线程无法初始化（Ogre 的 EGL 走 Mesa dri2 路径，NVIDIA 无 DRI 驱动），
会导致 world 加载挂起。因此本工程：

- **不加载 Sensors 系统**（world 中移除 `gz-sim-sensors-system` 插件）
- **不使用 gz 内置激光传感器**（URDF 中无 sensor 定义）
- 改为 **`virtual_laser_node`**：订阅真实 `/odom`，结合与 world 一致的障碍物布局，
  做射线-AABB 求交发布标准 `/scan`，避障与 RViz 可视化完全正常

若在其它机器（GPU 渲染正常的 x86）上使用，可恢复 gz 传感器：
1. 在 `obstacle_world.sdf` 中重新添加 Sensors 系统插件
2. 在 `robot.urdf.xacro` 中恢复 `lidar` 传感器定义
3. 在 `gz_bridge.yaml` 中恢复 `/scan` 桥，并从 launch 移除 `virtual_laser_node`

## 调参

避障节点参数（launch 中已设默认值，也可用 `ros2 param set` 动态修改）：

| 参数 | 默认 | 含义 |
|------|------|------|
| `linear_speed` | 0.25 | 直行速度 m/s |
| `turn_speed` | 0.6 | 转向角速度 rad/s |
| `safe_distance` | 0.8 | 开始转向的安全距离 m |
| `danger_distance` | 0.45 | 危险距离 m（触发急停转向） |
| `min_turn_duration` | 0.6 | 转向最短保持时间 s（防抖动） |

`virtual_laser_node` 参数（launch 中可改）：

| 参数 | 默认 | 含义 |
|------|------|------|
| `samples` | 360 | 激光束数 |
| `max_range` | 10.0 | 最大测距 m |
| `update_rate` | 10.0 | 发布频率 Hz |
| `obstacles` | 与 world 一致 | 障碍物列表 `[[x,y,hx,hy],...]`（会被动态覆盖） |

`moving_obstacle_node` 参数（launch 中可改）：

| 参数 | 默认 | 含义 |
|------|------|------|
| `update_rate` | 20 | 位置指令频率 Hz |
| `obstacles` | 5 个障碍 + 4 面墙 | `[[name, x, y, hx, hy, amp, period, phase],...]`，正弦振幅(m)/周期(s)/相位 |

## 常用调试命令

```bash
ros2 topic echo /scan --field ranges      # 查看激光原始数据
ros2 topic echo /odom --field pose.pose.position  # 小车位置
ros2 topic echo /cmd_vel                  # 查看最终速度指令
ros2 topic echo /avoidance/debug_state    # 查看避障状态机（FORWARD/TURN/ESCAPE）
ros2 topic echo /obstacles/positions      # 移动障碍物实时位置
ros2 param set /obstacle_avoidance_node linear_speed 0.35
```

## 常见问题

- **小车不前进**：确认 `/scan`、`/cmd_vel` 有数据（`ros2 topic list` 检查），
  以及 Gazebo 中模型已生成（`gz model -m -w obstacle_world`）。
- **RViz 无激光**：确认 Fixed Frame 为 `base_link`，TF 正常（`ros2 run tf2_tools view_frames`）。
- **车碰撞卡死**：调大 `safe_distance`，或调小 `linear_speed`；若障碍物布局变化，
  需同步修改 `virtual_laser_node` 的 `obstacles` 参数。
