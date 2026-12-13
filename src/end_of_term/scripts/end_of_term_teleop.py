#!/usr/bin/env python3
"""Interactive terminal keyboard controller for end_of_term with AUTO-mode manual interlock."""

import json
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
  啟動預設：TELEOP 手動模式（自動導航 AUTO 期間將鎖定手動控制）

  移動控制 (僅限 TELEOP 手動模式有效；AUTO 導航中防呆鎖定):
    W / ↑ : 前進 (加速)     S / ↓ : 後退 (減速)
    A / ← : 左轉            D / → : 右轉
    Space / X : 立即急停並切回 TELEOP (永遠有效)

  房間導航 (自動切換為 AUTO 模式並鎖定手動移動):
    1 ~ 9 : 導航至 Room 1 ~ Room 9
    0     : 全屋巡檢模式 (Patrol Tour)
    C     : 取消目前導航

  模式與演算法:
    O : AUTO 導航模式       T : TELEOP 手動模式 (解除手動鎖定)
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

        self.create_subscription(String, '/end_of_term/status', self._on_status, 10)

        self.lin = 0.0
        self.ang = 0.0
        self.current_mode = 'TELEOP'
        self.nav_state = 'IDLE'
        self.controller = 'DWB'
        self.planner = 'AStar'

    def _on_status(self, msg: String):
        try:
            st = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        mode = st.get('mode')
        if mode:
            if mode != 'TELEOP' and self.current_mode == 'TELEOP':
                self.lin = 0.0
                self.ang = 0.0
            self.current_mode = mode
        if st.get('state'):
            self.nav_state = st['state']
        if st.get('controller'):
            self.controller = st['controller']
        if st.get('planner'):
            self.planner = st['planner']

    @property
    def is_manual_allowed(self) -> bool:
        return self.current_mode == 'TELEOP'

    def publish_vel(self):
        if not self.is_manual_allowed:
            return
        t = Twist()
        t.linear.x = self.lin
        t.angular.z = self.ang
        self.vel_pub.publish(t)

    def stop(self):
        self.lin = 0.0
        self.ang = 0.0
        self.current_mode = 'TELEOP'
        self.mode_pub.publish(String(data='x'))
        t = Twist()
        self.vel_pub.publish(t)
        print('\r[STOP] 急停並切回 TELEOP (lin=0.00, ang=0.00)            ', end='', flush=True)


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
                if node.is_manual_allowed and (abs(node.lin) > 1e-4 or abs(node.ang) > 1e-4):
                    node.publish_vel()
                continue

            if key in ('\x03', 'q', 'Q'):
                break

            k = key.lower()
            if k in ('w', 's', 'a', 'd'):
                if not node.is_manual_allowed:
                    print(
                        f'\r[防呆鎖定] 目前為 {node.current_mode} 模式，禁止手動控制！請先按 T 切手動或 Space 急停',
                        end='',
                        flush=True,
                    )
                    continue
                if k == 'w':
                    node.lin = min(0.48, round(node.lin + 0.08, 3))
                elif k == 's':
                    node.lin = max(-0.48, round(node.lin - 0.08, 3))
                elif k == 'a':
                    node.ang = min(1.80, round(node.ang + 0.25, 3))
                elif k == 'd':
                    node.ang = max(-1.80, round(node.ang - 0.25, 3))
                node.publish_vel()
                print(
                    f'\r[TELEOP] lin={node.lin:+.2f} m/s, ang={node.ang:+.2f} rad/s          ',
                    end='',
                    flush=True,
                )
            elif k in (' ', 'x'):
                node.stop()
            elif k in ('o', 't', 'v', 'c'):
                node.lin = 0.0
                node.ang = 0.0
                if k == 't':
                    node.current_mode = 'TELEOP'
                elif k == 'o':
                    node.current_mode = 'AUTO'
                elif k == 'v':
                    node.current_mode = 'WALL_FOLLOW'
                node.mode_pub.publish(String(data=k))
                print(
                    f'\r[MODE] Sent /mode = {k} (current: {node.current_mode})               ',
                    end='',
                    flush=True,
                )
            elif k == 'p':
                node.controller = 'PurePursuit' if node.controller == 'DWB' else 'DWB'
                node.ctrl_pub.publish(String(data=node.controller))
                print(
                    f'\r[ALGO] Local Controller -> {node.controller}                     ',
                    end='',
                    flush=True,
                )
            elif k == 'g':
                node.planner = 'Dijkstra' if node.planner == 'AStar' else 'AStar'
                node.plan_pub.publish(String(data=node.planner))
                print(
                    f'\r[ALGO] Global Planner -> {node.planner}                        ',
                    end='',
                    flush=True,
                )
            elif k.isdigit():
                node.lin = 0.0
                node.ang = 0.0
                node.current_mode = 'AUTO'
                room = int(k)
                node.room_pub.publish(Int32(data=room))
                label = 'Patrol Tour' if room == 0 else f'Room {room}'
                print(
                    f'\r[NAV2] Sent goal -> {label} (AUTO 模式已鎖定手動)              ',
                    end='',
                    flush=True,
                )
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        print('\n[end_of_term_teleop] Stopped.')
        node.lin = 0.0
        node.ang = 0.0
        if node.is_manual_allowed:
            node.publish_vel()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
