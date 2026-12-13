"""Typed Tool Registry and ROS 2 action executor for the self-built AI Agent."""

from dataclasses import dataclass
import threading
import time
from typing import Any, Callable, Dict, List, Optional

from .rooms import MAP_BOUNDS, get_room, is_pose_in_bounds, normalize_zone, rank_rooms_by_distance
from .world_state import WorldState


def _parse_bool(val: Any) -> Optional[bool]:
    if isinstance(val, bool):
        return val
    if isinstance(val, (int, float)):
        return bool(val)
    if isinstance(val, str):
        low = val.strip().lower()
        if low in ('true', '1', 'yes', 'on', 'enable', 'enabled', '開', '開啟'):
            return True
        if low in ('false', '0', 'no', 'off', 'disable', 'disabled', '關', '暫停', '停止'):
            return False
    return None


@dataclass
class RobotActuatorHooks:
    """Adapter hooks decoupling Agent logic from rclpy publishers (enables unit testing)."""

    publish_room: Callable[[int], None]
    publish_room_sequence: Callable[[List[int]], None]
    publish_custom_goal: Callable[[float, float, float], None]
    publish_mode: Callable[[str], None]
    publish_controller: Callable[[str], None]
    publish_planner: Callable[[str], None]
    publish_robot2_follow: Callable[[bool], None]
    publish_robot3_patrol: Callable[[bool], None]
    publish_zero_vel: Callable[[], None]


class ToolRegistry:
    """Validated whitelist of robot control and sensing tools callable by the Agent."""

    def __init__(
        self,
        world_state: WorldState,
        hooks: RobotActuatorHooks,
        nav_timeout_sec: float = 90.0,
    ):
        self.world_state = world_state
        self.hooks = hooks
        self.nav_timeout_sec = float(nav_timeout_sec)

    def execute(
        self,
        action: str,
        step_payload: Dict[str, Any],
        cancel_event: threading.Event,
        progress_cb: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> Dict[str, Any]:
        handler = getattr(self, f'_tool_{action}', None)
        if handler is None:
            return {
                'ok': False,
                'error': f'未知或不允許的工具名稱：{action}',
            }
        try:
            return handler(step_payload, cancel_event, progress_cb)
        except Exception as exc:
            return {
                'ok': False,
                'error': f'工具 {action} 執行例外：{exc}',
            }

    def _tool_get_world_state(
        self,
        _payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        return {'ok': True, 'world_state': self.world_state.snapshot()}

    def _tool_find_nearest_room(
        self,
        payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        zone = normalize_zone(payload.get('zone'))
        xy = self.world_state.get_leader_xy()
        if xy is None:
            # Fallback to default house spawn (-3.0, 1.0) if simulation not yet publishing pose
            xy = (-3.0, 1.0)
            pose_note = '尚未收到 /amcl_pose，改以預設起點 (-3.0, 1.0) 估算'
        else:
            pose_note = f'依據 Leader 即時座標 ({xy[0]:.2f}, {xy[1]:.2f}) 計算'

        ranked = rank_rooms_by_distance(xy[0], xy[1], zone=zone)
        return {
            'ok': True,
            'zone': zone,
            'note': pose_note,
            'nearest': ranked[0] if ranked else None,
            'ranking': ranked[:3],
        }

    def _attach_nav_recovery_hint(self, result: Dict[str, Any]) -> Dict[str, Any]:
        """Attach symmetric algorithm-switch recovery guidance on FAILED / TIMEOUT navigation."""
        if result.get('ok') or result.get('nav_result') not in ('FAILED', 'TIMEOUT'):
            return result

        cur_ctrl = str(result.get('controller') or self.world_state.nav_status.get('controller') or 'DWB')
        cur_plan = str(result.get('planner') or self.world_state.nav_status.get('planner') or 'AStar')
        alt_ctrl = 'DWB' if cur_ctrl == 'PurePursuit' else 'PurePursuit'
        alt_plan = 'Dijkstra' if cur_plan == 'AStar' else 'AStar'

        result['controller'] = cur_ctrl
        result['planner'] = cur_plan
        result['suggested_algorithm'] = {'controller': alt_ctrl, 'planner': alt_plan}

        hints = [
            f'目前演算法 ({cur_plan} + {cur_ctrl}) 導航失敗，'
            f'請先呼叫 set_navigation_algorithm({{"controller":"{alt_ctrl}","planner":"{alt_plan}"}}) 切換演算法後重試原目標'
        ]
        r3_peer = result.get('robot3_nearest_peer_m', -1.0)
        if isinstance(r3_peer, (int, float)) and 0 < r3_peer < 1.0:
            hints.append(f'Robot 3 距離僅 {r3_peer:.2f}m，建議一併暫停 Robot 3 後重試')
        result['recovery_hint'] = '；'.join(hints)
        return result

    def _tool_navigate_to_room(
        self,
        payload: Dict[str, Any],
        cancel_event: threading.Event,
        progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        raw_id = payload.get('room_id')
        if raw_id is None:
            raw_id = payload.get('room')
        if raw_id is None:
            return {'ok': False, 'error': '缺少必要參數 room_id (0~9)'}
        try:
            room_id = int(raw_id)
        except (TypeError, ValueError):
            return {'ok': False, 'error': f'room_id 必須為整數 0~9，收到：{raw_id}'}

        if room_id < 0 or room_id > 9:
            return {'ok': False, 'error': f'room_id 超出範圍 (0~9)：{room_id}'}

        # Full-house 8-room patrol tour (room_id=0) defaults to async dispatch so user isn't blocked 3 mins
        default_wait = room_id != 0
        wait_until_done = bool(payload.get('wait_until_done', default_wait))
        if room_id == 0:
            wait_until_done = False

        prev_seq = self.world_state.get_goal_seq()
        self.hooks.publish_room(room_id)

        if room_id == 0:
            time.sleep(0.35)
            return {
                'ok': True,
                'nav_result': 'DISPATCHED',
                'room_id': 0,
                'room_name': 'Patrol Tour (全屋巡檢 2→3→5→4→6→7→8→9)',
                'message': '已派發全屋巡檢任務，機器人正依序巡檢各房間',
            }

        room = get_room(room_id)
        if not wait_until_done:
            time.sleep(0.25)
            return {
                'ok': True,
                'nav_result': 'DISPATCHED',
                'room_id': room_id,
                'room_name': f'{room.zh_name} ({room.en_name})' if room else f'Room {room_id}',
                'message': f'已派發導航至 Room {room_id}（背景執行中）',
            }

        result = self.world_state.wait_for_navigation_result(
            prev_goal_seq=prev_seq,
            timeout_sec=self.nav_timeout_sec,
            cancel_event=cancel_event,
            progress_cb=progress_cb,
        )
        return self._attach_nav_recovery_hint(result)

    def _tool_navigate_room_sequence(
        self,
        payload: Dict[str, Any],
        cancel_event: threading.Event,
        progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        raw_ids = payload.get('room_ids')
        if raw_ids is None:
            raw_ids = payload.get('rooms')
        if not isinstance(raw_ids, list) or not raw_ids:
            return {'ok': False, 'error': '缺少有效參數 room_ids（例如 [2, 5, 9]）'}

        room_ids: List[int] = []
        for item in raw_ids:
            try:
                rid = int(item)
            except (TypeError, ValueError):
                return {'ok': False, 'error': f'room_ids 含非整數項目：{item}'}
            if rid < 1 or rid > 9:
                return {'ok': False, 'error': f'room_ids 項目超出 1~9 範圍：{rid}'}
            room_ids.append(rid)

        wait_until_done = bool(payload.get('wait_until_done', True))
        if not wait_until_done:
            self.hooks.publish_room_sequence(room_ids)
            time.sleep(0.3)
            return {
                'ok': True,
                'nav_result': 'DISPATCHED',
                'room_ids': room_ids,
                'message': f'已派發自訂多房間巡檢序列：{room_ids}',
            }

        completed: List[int] = []
        total_elapsed = 0.0
        any_meeting = False

        for idx, rid in enumerate(room_ids):
            if cancel_event.is_set():
                return {
                    'ok': False,
                    'nav_result': 'ABORTED_BY_USER',
                    'completed_rooms': completed,
                    'remaining_rooms': room_ids[idx:],
                    'elapsed_sec': round(total_elapsed, 1),
                    'meeting_detected': any_meeting,
                    'message': '序列導航已被使用者中止',
                }

            prev_seq = self.world_state.get_goal_seq()
            self.hooks.publish_room(rid)
            leg = self.world_state.wait_for_navigation_result(
                prev_goal_seq=prev_seq,
                timeout_sec=self.nav_timeout_sec,
                cancel_event=cancel_event,
                progress_cb=progress_cb,
            )
            total_elapsed += float(leg.get('elapsed_sec', 0.0) or 0.0)
            if leg.get('meeting_detected'):
                any_meeting = True

            if not leg.get('ok'):
                fail_res = {
                    'ok': False,
                    'nav_result': leg.get('nav_result', 'FAILED'),
                    'completed_rooms': completed,
                    'failed_room': rid,
                    'remaining_rooms': room_ids[idx:],
                    'elapsed_sec': round(total_elapsed, 1),
                    'meeting_detected': any_meeting,
                    'controller': leg.get('controller'),
                    'planner': leg.get('planner'),
                    'robot3_nearest_peer_m': leg.get('robot3_nearest_peer_m'),
                    'message': f'前往 Room {rid} 失敗：{leg.get("message", "")}',
                }
                return self._attach_nav_recovery_hint(fail_res)
            completed.append(rid)

        return {
            'ok': True,
            'nav_result': 'SUCCEEDED',
            'completed_rooms': completed,
            'elapsed_sec': round(total_elapsed, 1),
            'meeting_detected': any_meeting,
            'message': f'已依序完成所有房間導航：{completed}',
        }

    def _tool_navigate_to_pose(
        self,
        payload: Dict[str, Any],
        cancel_event: threading.Event,
        progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        if 'x' not in payload or 'y' not in payload:
            return {'ok': False, 'error': '缺少必要參數 x 與 y 座標'}
        try:
            x = float(payload['x'])
            y = float(payload['y'])
            yaw = float(payload.get('yaw', 0.0) or 0.0)
        except (TypeError, ValueError):
            return {'ok': False, 'error': '座標 x, y, yaw 必須為數值'}

        if not is_pose_in_bounds(x, y):
            return {
                'ok': False,
                'error': (
                    f'目標座標 ({x:.2f}, {y:.2f}) 超出安全地圖範圍 '
                    f'X[{MAP_BOUNDS["x_min"]}, {MAP_BOUNDS["x_max"]}], '
                    f'Y[{MAP_BOUNDS["y_min"]}, {MAP_BOUNDS["y_max"]}]'
                ),
            }

        wait_until_done = bool(payload.get('wait_until_done', True))
        prev_seq = self.world_state.get_goal_seq()
        self.hooks.publish_custom_goal(x, y, yaw)

        if not wait_until_done:
            time.sleep(0.25)
            return {
                'ok': True,
                'nav_result': 'DISPATCHED',
                'target': {'x': round(x, 2), 'y': round(y, 2), 'yaw': round(yaw, 2)},
                'message': f'已派發自訂座標導航 ({x:.2f}, {y:.2f})',
            }

        result = self.world_state.wait_for_navigation_result(
            prev_goal_seq=prev_seq,
            timeout_sec=self.nav_timeout_sec,
            cancel_event=cancel_event,
            progress_cb=progress_cb,
        )
        return self._attach_nav_recovery_hint(result)

    def _tool_set_navigation_algorithm(
        self,
        payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        ctrl_raw = str(payload.get('controller') or '').strip()
        plan_raw = str(payload.get('planner') or '').strip()

        if not ctrl_raw and not plan_raw:
            return {'ok': False, 'error': '請至少指定 controller (DWB/PurePursuit) 或 planner (AStar/Dijkstra)'}

        applied = {}
        if ctrl_raw:
            low = ctrl_raw.lower()
            if low in ('dwb',):
                ctrl_norm = 'DWB'
            elif low in ('purepursuit', 'pure_pursuit', 'rpp', 'regulated_pure_pursuit'):
                ctrl_norm = 'PurePursuit'
            else:
                return {'ok': False, 'error': f'不支援的區域控制器：{ctrl_raw}（僅支援 DWB / PurePursuit）'}
            self.hooks.publish_controller(ctrl_norm)
            applied['controller'] = ctrl_norm

        if plan_raw:
            low = plan_raw.lower()
            if low in ('astar', 'a*', 'a_star'):
                plan_norm = 'AStar'
            elif low in ('dijkstra',):
                plan_norm = 'Dijkstra'
            else:
                return {'ok': False, 'error': f'不支援的全域規劃器：{plan_raw}（僅支援 AStar / Dijkstra）'}
            self.hooks.publish_planner(plan_norm)
            applied['planner'] = plan_norm

        time.sleep(0.2)
        return {'ok': True, 'applied': applied, 'message': f'已即時切換導航演算法：{applied}'}

    def _tool_set_control_mode(
        self,
        payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        mode_raw = str(payload.get('mode') or '').strip().upper()
        mapping = {'AUTO': 'o', 'TELEOP': 't', 'WALL_FOLLOW': 'v'}
        if mode_raw not in mapping:
            return {'ok': False, 'error': f'不支援的模式：{mode_raw}（僅支援 AUTO / TELEOP / WALL_FOLLOW）'}
        self.hooks.publish_mode(mapping[mode_raw])
        time.sleep(0.15)
        return {'ok': True, 'mode': mode_raw, 'message': f'已切換控制模式為 {mode_raw}'}

    def _tool_set_robot2_follow(
        self,
        payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        raw_enabled = payload.get('enabled')
        enabled = _parse_bool(raw_enabled)
        if enabled is None:
            return {'ok': False, 'error': '缺少必要布林參數 enabled (true/false)'}
        self.hooks.publish_robot2_follow(enabled)
        self.world_state.update_robot2_enabled(enabled)
        time.sleep(0.15)
        return {
            'ok': True,
            'robot_2_follow': enabled,
            'message': f'Robot 2 跟隨已{"開啟" if enabled else "暫停"}',
        }

    def _tool_set_robot3_patrol(
        self,
        payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        raw_enabled = payload.get('enabled')
        enabled = _parse_bool(raw_enabled)
        if enabled is None:
            return {'ok': False, 'error': '缺少必要布林參數 enabled (true/false)'}
        self.hooks.publish_robot3_patrol(enabled)
        self.world_state.update_robot3_enabled(enabled)
        time.sleep(0.15)
        return {
            'ok': True,
            'robot_3_patrol': enabled,
            'message': f'Robot 3 自主巡航已{"開啟" if enabled else "暫停"}',
        }

    def _tool_cancel_navigation(
        self,
        _payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        self.hooks.publish_mode('c')
        time.sleep(0.15)
        return {'ok': True, 'message': '已取消目前 Nav2 導航任務'}

    def _tool_emergency_stop(
        self,
        _payload: Dict[str, Any],
        _cancel_event: threading.Event,
        _progress_cb: Optional[Callable[[Dict[str, Any]], None]],
    ) -> Dict[str, Any]:
        self.hooks.publish_mode('x')
        self.hooks.publish_zero_vel()
        return {'ok': True, 'message': '已執行緊急停止並切換至 TELEOP 模式'}
