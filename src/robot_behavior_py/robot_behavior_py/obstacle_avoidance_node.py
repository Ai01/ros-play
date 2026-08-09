#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""反应式避障节点。

订阅 /scan (LaserScan)，按三扇区（左/前/右）计算最近距离，
基于简单状态机发布 /cmd_vel_raw (Twist)，由 C++ 速度平滑节点接管。

状态机：
  - FORWARD  : 前方安全 -> 直行
  - TURN     : 前方过近 -> 转向空旷一侧（带最短保持时间，防止抖动）
  - ESCAPE   : 三面均过近 -> 原地旋转寻找出路
"""

import math

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String


class ObstacleAvoidanceNode(Node):
    """基于激光雷达的反应式避障节点。"""

    def __init__(self):
        super().__init__('obstacle_avoidance_node')

        # ---------- 可调参数 ----------
        self.declare_parameter('linear_speed', 0.25)     # 直行线速度 m/s
        self.declare_parameter('turn_speed', 0.6)        # 转向角速度 rad/s
        self.declare_parameter('safe_distance', 0.8)     # 安全距离 m
        self.declare_parameter('danger_distance', 0.45)  # 危险距离 m
        self.declare_parameter('front_half_angle', math.radians(30.0))  # 前方扇区半角
        self.declare_parameter('side_half_angle', math.radians(60.0))   # 侧方扇区半角
        self.declare_parameter('min_turn_duration', 0.6) # 转向最短保持时间 s
        self.declare_parameter('scan_timeout', 1.0)      # 激光数据超时 s
        self.declare_parameter('forward_turn_ratio', 0.15)  # 转向时残留的前进速度比例

        # 参数动态修改回调（方便调参）
        self.add_on_set_parameters_callback(self._on_params)

        # ---------- 订阅 / 发布 ----------
        self.sub_scan = self.create_subscription(
            LaserScan, 'scan', self._scan_cb, 10)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel_raw', 10)
        self.pub_debug = self.create_publisher(String, 'avoidance/debug_state', 10)

        # ---------- 内部状态 ----------
        self._scan = None          # 最近一帧激光
        self._scan_stamp = None
        self._state = 'FORWARD'
        self._turn_until = 0.0     # 转向保持截止时间
        self._turn_direction = 1.0 # +1 左转 / -1 右转
        self._state_lock = True

        # 控制周期 10 Hz
        self._timer = self.create_timer(0.1, self._control_loop)

        self.get_logger().info('obstacle_avoidance_node 已启动')

    # ------------------------------------------------------------------
    def _on_params(self, params):
        """参数修改时同步内部变量。"""
        for p in params:
            name = p.name
            value = p.value
            if name == 'linear_speed':
                self.linear_speed = value
            elif name == 'turn_speed':
                self.turn_speed = value
            elif name == 'safe_distance':
                self.safe_distance = value
            elif name == 'danger_distance':
                self.danger_distance = value
            elif name == 'front_half_angle':
                self.front_half_angle = value
            elif name == 'side_half_angle':
                self.side_half_angle = value
            elif name == 'min_turn_duration':
                self.min_turn_duration = value
            elif name == 'scan_timeout':
                self.scan_timeout = value
            elif name == 'forward_turn_ratio':
                self.forward_turn_ratio = value
        return SetParametersResult(successful=True)

    def _load_params(self):
        """一次性读取参数到内部变量。"""
        self.linear_speed = self.get_parameter('linear_speed').value
        self.turn_speed = self.get_parameter('turn_speed').value
        self.safe_distance = self.get_parameter('safe_distance').value
        self.danger_distance = self.get_parameter('danger_distance').value
        self.front_half_angle = self.get_parameter('front_half_angle').value
        self.side_half_angle = self.get_parameter('side_half_angle').value
        self.min_turn_duration = self.get_parameter('min_turn_duration').value
        self.scan_timeout = self.get_parameter('scan_timeout').value
        self.forward_turn_ratio = self.get_parameter('forward_turn_ratio').value

    # ------------------------------------------------------------------
    def _scan_cb(self, msg):
        self._scan = msg
        self._scan_stamp = self.get_clock().now()

    def _sector_min(self, angle_min, angle_max):
        """计算 [angle_min, angle_max] 扇区内最近有效距离（含 inf，忽略 nan）。"""
        if self._scan is None or len(self._scan.ranges) == 0:
            return float('inf')

        ranges = self._scan.ranges
        n = len(ranges)
        angle_inc = self._scan.angle_increment

        best = float('inf')
        # 角度按逆时针（LaserScan 标准约定，0 为车头方向）
        for i in range(n):
            a = self._scan.angle_min + i * angle_inc
            if a < angle_min or a > angle_max:
                continue
            r = ranges[i]
            if math.isnan(r):
                continue
            if r < best:
                best = r
        return best

    def _all_sector_min(self):
        """计算左 / 前 / 右三扇区最近距离。"""
        front = self._sector_min(-self.front_half_angle, self.front_half_angle)
        left = self._sector_min(self.front_half_angle, self.side_half_angle)
        right = self._sector_min(-self.side_half_angle, -self.front_half_angle)
        return left, front, right

    # ------------------------------------------------------------------
    def _control_loop(self):
        # 参数懒加载
        if self._state_lock:
            self._state_lock = False
            self._load_params()

        if self._scan is None:
            return

        # 数据超时保护：停驶
        if self._scan_stamp is not None:
            age = (self.get_clock().now() - self._scan_stamp).nanoseconds * 1e-9
            if age > self.scan_timeout:
                self._publish(0.0, 0.0, 'STOP_TIMEOUT')
                return

        left, front, right = self._all_sector_min()
        now = self.get_clock().now().nanoseconds * 1e-9

        cmd = Twist()
        state = self._state

        if self._state == 'FORWARD':
            if front <= self.danger_distance:
                # 三面均危险 -> 原地转（选更空旷一侧）
                if left <= self.danger_distance and right <= self.danger_distance:
                    self._state = 'ESCAPE'
                    self._turn_direction = 1.0 if left >= right else -1.0
                    state = 'ESCAPE'
                else:
                    self._state = 'TURN'
                    self._turn_direction = 1.0 if left > right else -1.0
                    self._turn_until = now + self.min_turn_duration
                    state = 'TURN'
            elif front <= self.safe_distance:
                # 进入减速区：缓慢前进并微调方向
                self._state = 'TURN'
                self._turn_direction = 1.0 if left > right else -1.0
                self._turn_until = now + self.min_turn_duration * 0.5
                state = 'TURN'
            else:
                cmd.linear.x = self.linear_speed
                state = 'FORWARD'

        elif self._state == 'TURN':
            if now >= self._turn_until:
                # 转向保持结束，前方重新安全则恢复直行
                if front > self.safe_distance:
                    self._state = 'FORWARD'
                    cmd.linear.x = self.linear_speed
                    state = 'FORWARD'
                else:
                    self._turn_until = now + self.min_turn_duration
                    cmd.linear.x = self.linear_speed * self.forward_turn_ratio
                    cmd.angular.z = self.turn_speed * self._turn_direction
                    state = 'TURN'
            else:
                cmd.linear.x = self.linear_speed * self.forward_turn_ratio
                cmd.angular.z = self.turn_speed * self._turn_direction
                state = 'TURN'

        elif self._state == 'ESCAPE':
            cmd.angular.z = self.turn_speed * self._turn_direction
            if front > self.safe_distance:
                self._state = 'FORWARD'
                cmd.linear.x = self.linear_speed
                cmd.angular.z = 0.0
                state = 'FORWARD'
            else:
                state = 'ESCAPE'

        self._publish(cmd.linear.x, cmd.angular.z, state)

    def _publish(self, lin, ang, state):
        cmd = Twist()
        cmd.linear.x = float(lin)
        cmd.angular.z = float(ang)
        self.pub_cmd.publish(cmd)

        dbg = String()
        dbg.data = state
        self.pub_debug.publish(dbg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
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
