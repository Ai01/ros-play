#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""移动障碍物节点（moving_obstacle_node）。

驱动 world 中 prismatic 滑台上的障碍物左右往复运动：
  - 对每个障碍物计算正弦轨迹 joint_pos = amp * sin(2π * t / period + phase)
  - 通过 /obstacle_N/cmd_pos (std_msgs/Float64) 发给 gz 的 JointPositionController
  - 同时把障碍物当前世界坐标发布到 /obstacles/positions (Float32MultiArray)
    格式：[x1, y1, hx1, hy1, x2, y2, hx2, hy2, ...]
    供 virtual_laser_node 使用，保证虚拟激光与真实障碍物位置一致。

障碍物参数通过 obstacles 传入，形如（JSON 字符串）：
  [[name, x, y, hx, hy, amp, period, phase], ...]
"""

import json
import math

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64, Float32MultiArray


class MovingObstacleNode(Node):
    def __init__(self):
        super().__init__('moving_obstacle_node')

        self.declare_parameter('obstacles', '[]')
        self.declare_parameter('update_rate', 20.0)

        self._obstacles = self._parse(
            self.get_parameter('obstacles').value)
        rate = float(self.get_parameter('update_rate').value)

        # 发布器：每个障碍物一个 cmd_pos + 一个总位置话题
        self._pub_cmds = {}
        for name, _x, _y, _hx, _hy, _a, _t, _p in self._obstacles:
            self._pub_cmds[name] = self.create_publisher(Float64, f'/{name}/cmd_pos', 10)
        self._pub_pos = self.create_publisher(
            Float32MultiArray, '/obstacles/positions', 10)

        self._t0 = None
        self._timer = self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'moving_obstacle_node 已启动：{len(self._obstacles)} 个移动障碍物')

    # ------------------------------------------------------------------
    @staticmethod
    def _parse(value):
        """解析障碍物参数为 [[name, x, y, hx, hy, amp, period, phase], ...]。"""
        if isinstance(value, str):
            try:
                value = json.loads(value)
            except Exception:
                try:
                    value = eval(value)  # noqa: S307 - 静态配置
                except Exception:
                    return []
        out = []
        for o in value:
            try:
                out.append([o[0]] + [float(v) for v in o[1:]])
            except Exception:
                continue
        return out

    # ------------------------------------------------------------------
    def _tick(self):
        if self._t0 is None:
            self._t0 = self.get_clock().now().nanoseconds * 1e-9

        now = self.get_clock().now().nanoseconds * 1e-9
        t = now - self._t0

        positions = []
        for name, x, y, hx, hy, amp, period, phase in self._obstacles:
            pos = amp * math.sin(2.0 * math.pi * t / period + phase)

            msg = Float64()
            msg.data = float(pos)
            self._pub_cmds[name].publish(msg)

            positions += [x, y + pos, hx, hy]

        arr = Float32MultiArray()
        arr.data = [float(v) for v in positions]
        self._pub_pos.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = MovingObstacleNode()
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
