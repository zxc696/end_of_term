"""Thread-safe real-time ROS 2 World State snapshot & navigation synchronizer."""

import json
import math
import threading
import time
from typing import Any, Callable, Dict, Optional

from .rooms import rank_rooms_by_distance


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class WorldState:
    """Maintains latest telemetry from Leader, Follower (Robot 2), Patrol (Robot 3), and LiDAR."""

    def __init__(self):
        self._lock = threading.RLock()
        self._cond = threading.Condition(self._lock)

        # Leader (Robot 1) pose & status
        self.leader_pose: Optional[Dict[str, Any]] = None
        self.nav_status: Dict[str, Any] = {
            'mode': 'TELEOP',
            'state': 'IDLE',
            'goal_seq': 0,
            'planner': 'AStar',
            'controller': 'DWB',
            'room': -1,
            'room_name': '',
            'target_x': 0.0,
            'target_y': 0.0,
            'distance_remaining': 0.0,
            'queued_count': 0,
            'queued_rooms': [],
            'message': 'Waiting for /end_of_term/status ...',
        }
        self.nav_status_updated_at: float = 0.0

        # Leader LiDAR 3-sector clearance
        self.lidar: Dict[str, Any] = {
            'front_m': None,
            'left_m': None,
            'right_m': None,
            'updated_at': 0.0,
        }

        # Follower (Robot 2)
        self.robot2_pose: Optional[Dict[str, Any]] = None
        self.robot2_follow_enabled: bool = True

        # Patrol (Robot 3)
        self.robot3_pose: Optional[Dict[str, Any]] = None
        self.robot3_status: Dict[str, Any] = {
            'enabled': True,
            'state': 'UNKNOWN',
            'wp': 0,
            'wp_total': 19,
            'nearest_peer_dist': -1.0,
            'message': 'Waiting for /robot_3/status ...',
        }

    def update_leader_pose(self, x: float, y: float, yaw: float, source: str = 'amcl') -> None:
        with self._lock:
            if source == 'odom' and self.leader_pose and self.leader_pose.get('source') == 'amcl':
                # Keep AMCL pose authoritative once available
                if (time.monotonic() - self.leader_pose.get('updated_at', 0.0)) < 5.0:
                    return
            self.leader_pose = {
                'x': round(float(x), 2),
                'y': round(float(y), 2),
                'yaw_deg': round(math.degrees(float(yaw)), 1),
                'source': source,
                'updated_at': time.monotonic(),
            }

    def update_nav_status_json(self, raw_json: str) -> None:
        try:
            data = json.loads(raw_json)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return
        with self._cond:
            self.nav_status.update(data)
            self.nav_status_updated_at = time.monotonic()
            self._cond.notify_all()

    def update_lidar(self, front_m: float, left_m: float, right_m: float) -> None:
        with self._lock:
            self.lidar = {
                'front_m': round(front_m, 2) if front_m < 50.0 else None,
                'left_m': round(left_m, 2) if left_m < 50.0 else None,
                'right_m': round(right_m, 2) if right_m < 50.0 else None,
                'updated_at': time.monotonic(),
            }

    def update_robot2_pose(self, x: float, y: float, yaw: float) -> None:
        with self._lock:
            self.robot2_pose = {
                'x': round(float(x), 2),
                'y': round(float(y), 2),
                'yaw_deg': round(math.degrees(float(yaw)), 1),
                'updated_at': time.monotonic(),
            }

    def update_robot2_enabled(self, enabled: bool) -> None:
        with self._lock:
            self.robot2_follow_enabled = bool(enabled)

    def update_robot3_pose(self, x: float, y: float, yaw: float) -> None:
        with self._lock:
            self.robot3_pose = {
                'x': round(float(x), 2),
                'y': round(float(y), 2),
                'yaw_deg': round(math.degrees(float(yaw)), 1),
                'updated_at': time.monotonic(),
            }

    def update_robot3_status_json(self, raw_json: str) -> None:
        try:
            data = json.loads(raw_json)
        except json.JSONDecodeError:
            return
        if not isinstance(data, dict):
            return
        with self._cond:
            self.robot3_status.update(data)
            self._cond.notify_all()

    def update_robot3_enabled(self, enabled: bool) -> None:
        with self._lock:
            self.robot3_status['enabled'] = bool(enabled)

    def get_goal_seq(self) -> int:
        with self._lock:
            return int(self.nav_status.get('goal_seq', 0) or 0)

    def get_leader_xy(self) -> Optional[tuple]:
        with self._lock:
            if self.leader_pose is None:
                return None
            return (float(self.leader_pose['x']), float(self.leader_pose['y']))

    def snapshot(self) -> Dict[str, Any]:
        """Full structured world state for tool responses."""
        with self._lock:
            leader_xy = None
            nearest_room = None
            if self.leader_pose:
                leader_xy = (self.leader_pose['x'], self.leader_pose['y'])
                ranked = rank_rooms_by_distance(leader_xy[0], leader_xy[1])
                if ranked:
                    nearest_room = ranked[0]

            r2_dist = None
            if leader_xy and self.robot2_pose:
                r2_dist = round(
                    math.hypot(
                        self.robot2_pose['x'] - leader_xy[0],
                        self.robot2_pose['y'] - leader_xy[1],
                    ),
                    2,
                )

            r3_dist = None
            if leader_xy and self.robot3_pose:
                r3_dist = round(
                    math.hypot(
                        self.robot3_pose['x'] - leader_xy[0],
                        self.robot3_pose['y'] - leader_xy[1],
                    ),
                    2,
                )

            return {
                'leader': {
                    'pose': (
                        {
                            'x': self.leader_pose['x'],
                            'y': self.leader_pose['y'],
                            'yaw_deg': self.leader_pose['yaw_deg'],
                        }
                        if self.leader_pose
                        else None
                    ),
                    'nearest_room': nearest_room,
                    'mode': self.nav_status.get('mode'),
                    'nav_state': self.nav_status.get('state'),
                    'planner': self.nav_status.get('planner'),
                    'controller': self.nav_status.get('controller'),
                    'active_room': self.nav_status.get('room'),
                    'active_room_name': self.nav_status.get('room_name'),
                    'distance_remaining_m': self.nav_status.get('distance_remaining'),
                    'lidar_clearance_m': {
                        'front': self.lidar.get('front_m'),
                        'left': self.lidar.get('left_m'),
                        'right': self.lidar.get('right_m'),
                    },
                },
                'robot_2_follower': {
                    'follow_enabled': self.robot2_follow_enabled,
                    'pose': (
                        {'x': self.robot2_pose['x'], 'y': self.robot2_pose['y']}
                        if self.robot2_pose
                        else None
                    ),
                    'dist_to_leader_m': r2_dist,
                },
                'robot_3_patrol': {
                    'patrol_enabled': self.robot3_status.get('enabled'),
                    'state': self.robot3_status.get('state'),
                    'pose': (
                        {'x': self.robot3_pose['x'], 'y': self.robot3_pose['y']}
                        if self.robot3_pose
                        else None
                    ),
                    'dist_to_leader_m': r3_dist,
                    'nearest_peer_dist_m': self.robot3_status.get('nearest_peer_dist'),
                    'waypoint': f"{self.robot3_status.get('wp', 0)}/{self.robot3_status.get('wp_total', 19)}",
                },
            }

    def compact_summary(self) -> str:
        """Token-efficient JSON summary (~75 tokens) injected into Agent prompts."""
        snap = self.snapshot()
        ld = snap['leader']
        r2 = snap['robot_2_follower']
        r3 = snap['robot_3_patrol']
        compact = {
            'leader': [ld['pose']['x'], ld['pose']['y']] if ld['pose'] else None,
            'near_room': ld['nearest_room']['room_id'] if ld['nearest_room'] else None,
            'mode': ld['mode'],
            'nav': ld['nav_state'],
            'alg': f"{ld['planner']}+{ld['controller']}",
            'front_m': ld['lidar_clearance_m']['front'],
            'r2': {'on': r2['follow_enabled'], 'd': r2['dist_to_leader_m']},
            'r3': {'on': r3['patrol_enabled'], 'st': r3['state'], 'd': r3['dist_to_leader_m']},
        }
        return json.dumps(compact, ensure_ascii=False, separators=(',', ':'))

    def wait_for_navigation_result(
        self,
        prev_goal_seq: int,
        timeout_sec: float,
        cancel_event: threading.Event,
        progress_cb: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> Dict[str, Any]:
        """Wait deterministically for a dispatched navigation goal to finish.

        Tracks `goal_seq > prev_goal_seq` so repeated navigation to the same room
        never confuses a stale SUCCEEDED message with the newly sent goal.
        """
        start = time.monotonic()
        accepted_seq: Optional[int] = None
        meeting_detected = False
        last_progress_emit = 0.0

        while True:
            elapsed = time.monotonic() - start
            if cancel_event.is_set():
                return {
                    'ok': False,
                    'nav_result': 'ABORTED_BY_USER',
                    'elapsed_sec': round(elapsed, 1),
                    'meeting_detected': meeting_detected,
                    'message': '任務已被使用者或人工接管中止',
                }

            if elapsed >= timeout_sec:
                return {
                    'ok': False,
                    'nav_result': 'TIMEOUT',
                    'elapsed_sec': round(elapsed, 1),
                    'meeting_detected': meeting_detected,
                    'message': f'導航超過 {timeout_sec:.0f} 秒仍未完成',
                }

            with self._cond:
                st = dict(self.nav_status)
                r3_state = str(self.robot3_status.get('state', ''))
                r3_peer = float(self.robot3_status.get('nearest_peer_dist', -1.0) or -1.0)
                lidar_front = self.lidar.get('front_m')

                if r3_state == 'PASSING_MEETING':
                    meeting_detected = True

                cur_seq = int(st.get('goal_seq', 0) or 0)
                cur_state = str(st.get('state', 'IDLE'))

                if cur_seq > prev_goal_seq:
                    accepted_seq = cur_seq

                # If navigation node hasn't updated goal_seq yet (e.g., node not running)
                if accepted_seq is None:
                    if elapsed > 6.0:
                        return {
                            'ok': False,
                            'nav_result': 'NO_RESPONSE',
                            'elapsed_sec': round(elapsed, 1),
                            'meeting_detected': meeting_detected,
                            'message': 'end_of_term_navigation 節點未回應新目標，請確認 Nav2 已啟動',
                        }
                else:
                    if cur_state in ('SUCCEEDED', 'FAILED', 'CANCELED'):
                        result = {
                            'ok': cur_state == 'SUCCEEDED',
                            'nav_result': cur_state,
                            'goal_seq': accepted_seq,
                            'room': st.get('room'),
                            'room_name': st.get('room_name'),
                            'controller': st.get('controller'),
                            'planner': st.get('planner'),
                            'distance_remaining_m': st.get('distance_remaining'),
                            'elapsed_sec': round(elapsed, 1),
                            'meeting_detected': meeting_detected,
                            'robot3_state': r3_state,
                            'robot3_nearest_peer_m': r3_peer,
                            'front_clearance_m': lidar_front,
                            'message': st.get('message', ''),
                        }
                        if self.leader_pose:
                            result['leader_pose'] = {
                                'x': self.leader_pose['x'],
                                'y': self.leader_pose['y'],
                            }
                        return result

                    # Periodic progress telemetry callback (every 2s)
                    now = time.monotonic()
                    if progress_cb and (now - last_progress_emit) >= 2.0:
                        last_progress_emit = now
                        progress_cb({
                            'goal_seq': accepted_seq,
                            'room': st.get('room'),
                            'room_name': st.get('room_name'),
                            'distance_remaining_m': st.get('distance_remaining', 0.0),
                            'elapsed_sec': round(elapsed, 1),
                            'meeting_detected': meeting_detected,
                            'controller': st.get('controller'),
                            'planner': st.get('planner'),
                        })

                self._cond.wait(timeout=0.25)
