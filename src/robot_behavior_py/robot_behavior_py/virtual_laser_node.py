#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""虚拟激光雷达节点（virtual_laser_node）。

背景：本机（NVIDIA GB10 / DGX Spark, aarch64）上 Gazebo Harmonic 的 Sensors 系统
渲染线程无法初始化（Ogre EGL 走 Mesa dri2 路径，NVIDIA 无 DRI 驱动），导致激光
传感器无法发布。此节点绕开 Sensors 系统：订阅 /odom 获取小车位姿，结合静态障碍物
布局（与 world 文件一致）做射线-AABB 求交，发布标准的 /scan (LaserScan)，
保证避障节点与 RViz 的激光可视化正常工作。

障碍物通过字符串参数 obstacles 传入，形如：
  "[[x,y,hx,hy],[x,y,hx,hy],...]"  （中心坐标 + 半宽 + 半长，与 world 一致）
"""

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray


class VirtualLaserNode(Node):
    def __init__(self):
        super().__init__('virtual_laser_node')

        self.declare_parameter('frame_id', 'laser_link')
        self.declare_parameter('samples', 360)
        self.declare_parameter('max_range', 10.0)
        self.declare_parameter('min_range', 0.1)
        self.declare_parameter('update_rate', 10.0)
        self.declare_parameter('fov', math.radians(360.0))
        self.declare_parameter('obstacles', '[]')

        self._frame_id = self.get_parameter('frame_id').value
        self._samples = int(self.get_parameter('samples').value)
        self._max_range = float(self.get_parameter('max_range').value)
        self._min_range = float(self.get_parameter('min_range').value)
        self._fov = float(self.get_parameter('fov').value)
        self._update_rate = float(self.get_parameter('update_rate').value)
        self._obstacles = self._parse_obstacles(
            self.get_parameter('obstacles').value)

        self._odom = None
        self.sub_odom = self.create_subscription(Odometry, 'odom', self._odom_cb, 10)
        self.pub_scan = self.create_publisher(LaserScan, 'scan', 10)

        # 订阅移动障碍物位置（moving_obstacle_node 发布），动态更新障碍物
        self.sub_obstacles = self.create_subscription(
            Float32MultiArray, '/obstacles/positions', self._obstacles_cb, 10)

        self._timer = self.create_timer(1.0 / self._update_rate, self._publish_scan)

        self.get_logger().info(
            f'virtual_laser_node 已启动：{self._samples} 束 / '
            f'{math.degrees(self._fov):.0f} deg / {self._max_range:.1f} m，'
            f'{len(self._obstacles)} 个障碍物')

    def _obstacles_cb(self, msg):
        """用移动障碍物节点发布的实时位置覆盖静态障碍物列表。"""
        data = list(msg.data)
        obs = []
        # 格式：[x, y, hx, hy, x, y, hx, hy, ...]
        for i in range(0, len(data) - 3, 4):
            obs.append([data[i], data[i + 1], data[i + 2], data[i + 3]])
        if obs:
            self._obstacles = obs

    # ------------------------------------------------------------------
    @staticmethod
    def _parse_obstacles(value):
        """将字符串或列表解析为 [[x, y, hx, hy], ...]。"""
        items = value
        if isinstance(value, str):
            try:
                items = eval(value)  # noqa: S307 - 仅解析启动时静态配置
            except Exception:
                return []
        if not isinstance(items, (list, tuple)):
            return []
        out = []
        for o in items:
            try:
                out.append([float(v) for v in o])
            except Exception:
                pass
        return out

    def _odom_cb(self, msg):
        self._odom = msg

    # ------------------------------------------------------------------
    @staticmethod
    def _ray_aabb(ox, oy, dx, dy, cx, cy, hx, hy):
        """2D 射线 (o->方向 d) 与 AABB（中心 cx,cy，半宽 hx,hy）求交（slab method）。

        返回最近交点距离 t（t>=0），无交点返回 None。
        """
        tmin, tmax = 0.0, float('inf')

        # x 轴 slab
        if abs(dx) < 1e-12:
            if ox < cx - hx or ox > cx + hx:
                return None
        else:
            t1 = (cx - hx - ox) / dx
            t2 = (cx + hx - ox) / dx
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None

        # y 轴 slab
        if abs(dy) < 1e-12:
            if oy < cy - hy or oy > cy + hy:
                return None
        else:
            t1 = (cy - hy - oy) / dy
            t2 = (cy + hy - oy) / dy
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None

        if tmax < 0:
            return None
        return tmin if tmin >= 0 else tmax

    # ------------------------------------------------------------------
    def _publish_scan(self):
        if self._odom is None:
            return

        x = self._odom.pose.pose.position.x
        y = self._odom.pose.pose.position.y
        q = self._odom.pose.pose.orientation
        # 四元数 -> yaw
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        angle_increment = self._fov / self._samples
        ranges = []
        for i in range(self._samples):
            a = -self._fov / 2.0 + i * angle_increment + yaw
            dx, dy = math.cos(a), math.sin(a)
            dist = self._max_range
            for (cx, cy, hx, hy) in self._obstacles:
                t = self._ray_aabb(x, y, dx, dy, cx, cy, hx, hy)
                if t is not None and t > self._min_range and t < dist:
                    dist = t
            ranges.append(round(dist, 4))

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.angle_min = -self._fov / 2.0
        msg.angle_max = self._fov / 2.0
        msg.angle_increment = angle_increment
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / self._update_rate
        msg.range_min = self._min_range
        msg.range_max = self._max_range
        msg.ranges = ranges
        msg.intensities = []
        self.pub_scan.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VirtualLaserNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
