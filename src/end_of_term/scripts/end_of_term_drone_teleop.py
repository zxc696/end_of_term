#!/usr/bin/env python3
"""Dedicated interactive keyboard flight controller terminal for the end_of_term UAV drone."""

import json
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


HELP_BANNER = """
========================================================================
       end_of_term UAV Drone — Dedicated Keyboard Flight Console
========================================================================
  [水平移動 (地圖方向 World Frame)]
    W / S : 向北 (+Y) / 向南 (-Y)
    A / D : 向西 (-X) / 向東 (+X)

  [高度升降 & 偏航旋轉]
    R / F 或 ↑ / ↓ : 上升 (+Z) / 下降 (-Z)  [最高限制 2.50 m = 最高牆高]
    Q / E 或 ← / → : 機頭左轉 / 機頭右轉

  [一鍵動作與高度預設]
    T     : 起飛至窗戶中心高度 (1.10 m)
    L     : 平穩降落 (Land)
    1     : 調整至窗戶可穿越高度 (1.10 m)
    2     : 爬升至最高牆面高度上限 (2.50 m)
    Space : 緊急懸停急煞 (Hover)
    M     : 切換 地圖方向(World) / 機頭方向(Body)
    Ctrl+C / X : 懸停並離開
========================================================================
"""


class DroneTeleopNode(Node):
    def __init__(self):
        super().__init__('end_of_term_drone_teleop')
        self.world_pub = self.create_publisher(Twist, '/drone/cmd_vel_world', 10)
        self.body_pub = self.create_publisher(Twist, '/drone/cmd_vel', 10)
        self.cmd_pub = self.create_publisher(String, '/drone/command', 10)
        self.status_sub = self.create_subscription(
            String, '/drone/status', self._on_status, 10
        )
        self.control_frame = 'world'
        self.xy_speed = 1.0
        self.z_speed = 0.75
        self.yaw_speed = 1.35
        self.latest_status = {}

    def _on_status(self, msg: String):
        try:
            self.latest_status = json.loads(msg.data)
        except Exception:
            pass

    def publish_vel(self, vx=0.0, vy=0.0, vz=0.0, yaw=0.0):
        t = Twist()
        t.linear.x = float(vx)
        t.linear.y = float(vy)
        t.linear.z = float(vz)
        t.angular.z = float(yaw)
        if self.control_frame == 'world':
            self.world_pub.publish(t)
        else:
            self.body_pub.publish(t)

    def send_cmd(self, text: str):
        m = String()
        m.data = text
        self.cmd_pub.publish(m)

    def print_status_line(self):
        st = self.latest_status
        if not st:
            return
        line = (
            f"\r[{st.get('state', '?'):10s}] "
            f"pos=({st.get('x', 0.0):+5.2f}, {st.get('y', 0.0):+5.2f}, "
            f"z={st.get('z', 0.0):4.2f}m / top={st.get('top_z', 0.0):4.2f}m) "
            f"zone={st.get('zone', '?'):7s} "
            f"win={'OK' if st.get('in_window_band') else 'ADJ'} "
            f"wall={'BLOCK' if st.get('wall_contact') else 'CLEAR'} "
            f"ceil={'MAX' if st.get('ceiling_limited') else 'OK '} "
            f"frame={self.control_frame:5s}   "
        )
        sys.stdout.write(line)
        sys.stdout.flush()


def read_key(timeout=0.08):
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if not rlist:
        return ''
    ch = sys.stdin.read(1)
    if ch == '\x1b':
        r2, _, _ = select.select([sys.stdin], [], [], 0.01)
        if r2:
            seq = sys.stdin.read(2)
            return ch + seq
    return ch


def main():
    rclpy.init()
    node = DroneTeleopNode()

    if not sys.stdin.isatty():
        print('[end_of_term_drone_teleop] Interactive TTY required.')
        node.destroy_node()
        rclpy.shutdown()
        return

    print(HELP_BANNER)
    old_attr = termios.tcgetattr(sys.stdin)
    last_motion = 0.0
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            key = read_key(0.06)
            if not key:
                if last_motion > 0.0 and (time.monotonic() - last_motion) > 0.25:
                    node.publish_vel(0.0, 0.0, 0.0, 0.0)
                    last_motion = 0.0
                node.print_status_line()
                continue

            if key in ('\x03', 'x', 'X'):
                node.publish_vel(0.0, 0.0, 0.0, 0.0)
                node.send_cmd('hover')
                print('\n[Drone Teleop] Hovering and exiting.')
                break

            if key == ' ':
                node.publish_vel(0.0, 0.0, 0.0, 0.0)
                node.send_cmd('hover')
                last_motion = 0.0
            elif key in ('t', 'T'):
                node.send_cmd('takeoff')
            elif key in ('l', 'L'):
                node.send_cmd('land')
            elif key == '1':
                node.send_cmd('set_alt:1.10')
            elif key == '2':
                node.send_cmd('set_alt:2.50')
            elif key in ('m', 'M'):
                node.control_frame = 'body' if node.control_frame == 'world' else 'world'
            elif key in ('w', 'W'):
                if node.control_frame == 'world':
                    node.publish_vel(0.0, node.xy_speed, 0.0, 0.0)
                else:
                    node.publish_vel(node.xy_speed, 0.0, 0.0, 0.0)
                last_motion = time.monotonic()
            elif key in ('s', 'S'):
                if node.control_frame == 'world':
                    node.publish_vel(0.0, -node.xy_speed, 0.0, 0.0)
                else:
                    node.publish_vel(-node.xy_speed, 0.0, 0.0, 0.0)
                last_motion = time.monotonic()
            elif key in ('a', 'A'):
                if node.control_frame == 'world':
                    node.publish_vel(-node.xy_speed, 0.0, 0.0, 0.0)
                else:
                    node.publish_vel(0.0, node.xy_speed, 0.0, 0.0)
                last_motion = time.monotonic()
            elif key in ('d', 'D'):
                if node.control_frame == 'world':
                    node.publish_vel(node.xy_speed, 0.0, 0.0, 0.0)
                else:
                    node.publish_vel(0.0, -node.xy_speed, 0.0, 0.0)
                last_motion = time.monotonic()
            elif key in ('r', 'R', '\x1b[A'):
                node.publish_vel(0.0, 0.0, node.z_speed, 0.0)
                last_motion = time.monotonic()
            elif key in ('f', 'F', '\x1b[B'):
                node.publish_vel(0.0, 0.0, -node.z_speed, 0.0)
                last_motion = time.monotonic()
            elif key in ('q', 'Q', '\x1b[D'):
                node.publish_vel(0.0, 0.0, 0.0, node.yaw_speed)
                last_motion = time.monotonic()
            elif key in ('e', 'E', '\x1b[C'):
                node.publish_vel(0.0, 0.0, 0.0, -node.yaw_speed)
                last_motion = time.monotonic()

            node.print_status_line()
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_attr)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
