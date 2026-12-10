#!/usr/bin/env python3
"""Interactive terminal keyboard controller for end_of_term (WASD / Arrows / Rooms 1-9 / Modes)."""

import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, String


BANNER = """
============================================================
  end_of_term 鍵盤控制終端機 (Keyboard Teleop & Room Control)
============================================================
  移動控制 (自動切換為 TELEOP 模式):
    W / ↑ : 前進 (加速)     S / ↓ : 後退 (減速)
    A / ← : 左轉            D / → : 右轉
    Space / X : 立即停止 (0, 0)

  房間導航 (自動切換為 AUTO 模式):
    1 ~ 9 : 導航至 Room 1 ~ Room 9
    0     : 全屋巡檢模式 (Patrol Tour)
    C     : 取消目前導航

  模式與演算法:
    O : AUTO 導航模式       T : TELEOP 手動模式
    V : WALL_FOLLOW 避障模式
    P : 即時切換 DWB <-> Regulated Pure Pursuit
    G : 即時切換 A*  <-> Dijkstra
    Q / Ctrl+C : 結束鍵盤控制視窗
============================================================
"""


class EndOfTermTeleop(Node):
    def __init__(self):
        super().__init__('end_of_term_teleop')
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.mode_pub = self.create_publisher(String, '/mode', 10)
        self.room_pub = self.create_publisher(Int32, '/room_num', 10)
        self.ctrl_pub = self.create_publisher(String, '/end_of_term/select_controller', 10)
        self.plan_pub = self.create_publisher(String, '/end_of_term/select_planner', 10)

        self.lin = 0.0
        self.ang = 0.0
        self.in_teleop = False
        self.controller = 'DWB'
        self.planner = 'AStar'

    def publish_vel(self):
        t = Twist()
        t.linear.x = self.lin
        t.angular.z = self.ang
        self.vel_pub.publish(t)

    def ensure_teleop(self):
        if not self.in_teleop:
            self.mode_pub.publish(String(data='t'))
            self.in_teleop = True

    def stop(self):
        self.lin = 0.0
        self.ang = 0.0
        self.mode_pub.publish(String(data='x'))
        self.in_teleop = True
        self.publish_vel()
        print('\r[STOP] lin=0.00 m/s, ang=0.00 rad/s          ', end='', flush=True)


def read_key(timeout=0.05):
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if not rlist:
        return None
    ch = sys.stdin.read(1)
    if ch == '\x1b':
        r2, _, _ = select.select([sys.stdin], [], [], 0.02)
        if r2:
            s1 = sys.stdin.read(1)
            if s1 == '[':
                r3, _, _ = select.select([sys.stdin], [], [], 0.02)
                if r3:
                    s2 = sys.stdin.read(1)
                    return {'A': 'w', 'B': 's', 'D': 'a', 'C': 'd'}.get(s2)
        return None
    return ch


def main():
    if not sys.stdin.isatty():
        print('[end_of_term_teleop] Error: stdin is not a TTY. Run inside a terminal window.')
        sys.exit(1)

    rclpy.init()
    node = EndOfTermTeleop()

    old_settings = termios.tcgetattr(sys.stdin)
    print(BANNER, flush=True)

    try:
        tty.setraw(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            key = read_key(0.05)
            if key is None:
                if node.in_teleop and (abs(node.lin) > 1e-4 or abs(node.ang) > 1e-4):
                    node.publish_vel()
                continue

            if key in ('\x03', 'q', 'Q'):
                break

            k = key.lower()
            if k == 'w':
                node.ensure_teleop()
                node.lin = min(0.26, round(node.lin + 0.05, 3))
                node.publish_vel()
                print(f'\r[TELEOP] lin={node.lin:+.2f} m/s, ang={node.ang:+.2f} rad/s     ', end='', flush=True)
            elif k == 's':
                node.ensure_teleop()
                node.lin = max(-0.26, round(node.lin - 0.05, 3))
                node.publish_vel()
                print(f'\r[TELEOP] lin={node.lin:+.2f} m/s, ang={node.ang:+.2f} rad/s     ', end='', flush=True)
            elif k == 'a':
                node.ensure_teleop()
                node.ang = min(1.20, round(node.ang + 0.15, 3))
                node.publish_vel()
                print(f'\r[TELEOP] lin={node.lin:+.2f} m/s, ang={node.ang:+.2f} rad/s     ', end='', flush=True)
            elif k == 'd':
                node.ensure_teleop()
                node.ang = max(-1.20, round(node.ang - 0.15, 3))
                node.publish_vel()
                print(f'\r[TELEOP] lin={node.lin:+.2f} m/s, ang={node.ang:+.2f} rad/s     ', end='', flush=True)
            elif k in (' ', 'x'):
                node.stop()
            elif k in ('o', 't', 'v', 'c'):
                node.lin = 0.0
                node.ang = 0.0
                node.in_teleop = (k == 't')
                node.mode_pub.publish(String(data=k))
                print(f'\r[MODE] Sent /mode = {k}                           ', end='', flush=True)
            elif k == 'p':
                node.controller = 'PurePursuit' if node.controller == 'DWB' else 'DWB'
                node.ctrl_pub.publish(String(data=node.controller))
                print(f'\r[ALGO] Local Controller -> {node.controller}              ', end='', flush=True)
            elif k == 'g':
                node.planner = 'Dijkstra' if node.planner == 'AStar' else 'AStar'
                node.plan_pub.publish(String(data=node.planner))
                print(f'\r[ALGO] Global Planner -> {node.planner}                 ', end='', flush=True)
            elif k.isdigit():
                node.lin = 0.0
                node.ang = 0.0
                node.in_teleop = False
                room = int(k)
                node.room_pub.publish(Int32(data=room))
                label = 'Patrol Tour' if room == 0 else f'Room {room}'
                print(f'\r[NAV2] Sent goal -> {label}                       ', end='', flush=True)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print('\n[end_of_term_teleop] Stopped.')
        node.lin = 0.0
        node.ang = 0.0
        node.publish_vel()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
