#!/usr/bin/env python3
"""ROS 2 Node for the end_of_term Self-Built Local LLM AI Agent.

Features:
  - Live Ollama model hot-switching (gemma3:4b / llama3.2:3b / any installed model)
  - FIFO multi-command queue (accepts batch commands or sequential inputs and runs in order)
  - Stateless per-command auto-clear (clears previous command context after every command)
  - Automatic takeover to AUTO mode + <10ms emergency safety fast-path + human override abort
"""

from collections import deque
import json
import math
import threading
import time
from typing import Any, Deque, Dict, List, Optional
import uuid

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32, String

from end_of_term_agent.agent_engine import (
    ReActAgentEngine,
    detect_safety_fast_path,
    split_multi_commands,
)
from end_of_term_agent.llm_client import LocalLLMClient
from end_of_term_agent.prompts import SYSTEM_PROMPT
from end_of_term_agent.tools import RobotActuatorHooks, ToolRegistry
from end_of_term_agent.world_state import WorldState, quat_to_yaw


class EndOfTermAgentNode(Node):
    """Bridges live ROS 2 telemetry and actuators to the queued stateless ReAct Agent."""

    def __init__(self):
        super().__init__('end_of_term_agent')

        self.declare_parameter('llm_provider', 'ollama')
        self.declare_parameter('llm_url', 'http://127.0.0.1:11434')
        self.declare_parameter('llm_model', 'gemma3:4b')
        self.declare_parameter('llm_temperature', 0.1)
        self.declare_parameter('llm_num_ctx', 4096)
        self.declare_parameter('llm_num_predict', 512)
        self.declare_parameter('llm_keep_alive', '15m')
        self.declare_parameter('llm_api_key', '')
        self.declare_parameter('max_steps', 8)
        self.declare_parameter('nav_timeout_sec', 90.0)
        self.declare_parameter('warmup_on_start', True)

        provider = self.get_parameter('llm_provider').value
        base_url = self.get_parameter('llm_url').value
        model = self.get_parameter('llm_model').value
        temperature = float(self.get_parameter('llm_temperature').value)
        num_ctx = int(self.get_parameter('llm_num_ctx').value)
        num_predict = int(self.get_parameter('llm_num_predict').value)
        keep_alive = str(self.get_parameter('llm_keep_alive').value)
        api_key = str(self.get_parameter('llm_api_key').value)
        max_steps = int(self.get_parameter('max_steps').value)
        nav_timeout_sec = float(self.get_parameter('nav_timeout_sec').value)
        warmup_on_start = bool(self.get_parameter('warmup_on_start').value)

        self.world_state = WorldState()
        self.llm_client = LocalLLMClient(
            base_url=base_url,
            model=model,
            provider=provider,
            temperature=temperature,
            num_ctx=num_ctx,
            num_predict=num_predict,
            keep_alive=keep_alive,
            api_key=api_key,
        )

        # Agent status, model switch, and FIFO command queue state
        self._state_lock = threading.Lock()
        self._agent_state = 'INITIALIZING'
        self._agent_detail = f'啟動本地語言模型 {model} ...'
        self._llm_health: Dict[str, Any] = {
            'online': False,
            'model': model,
            'model_available': False,
            'available_models': [],
            'error': 'Checking...',
        }
        self._last_latency_ms = 0
        self._agent_sent_mode_until = 0.0

        self._model_switch_lock = threading.Lock()
        self._queue_cond = threading.Condition()
        self._command_queue: Deque[Dict[str, str]] = deque()
        self._active_command: Optional[Dict[str, str]] = None
        self._active_cancel_event: Optional[threading.Event] = None
        self._switching_model = False
        self._cancel_epoch = 0
        self._completed_count = 0
        self._shutdown_event = threading.Event()

        # Publishers (Robot Control)
        self.room_pub = self.create_publisher(Int32, '/room_num', 10)
        self.room_seq_pub = self.create_publisher(String, '/end_of_term/room_sequence', 10)
        self.custom_goal_pub = self.create_publisher(PoseStamped, '/end_of_term/custom_goal', 10)
        self.mode_pub = self.create_publisher(String, '/mode', 10)
        self.ctrl_pub = self.create_publisher(String, '/end_of_term/select_controller', 10)
        self.plan_pub = self.create_publisher(String, '/end_of_term/select_planner', 10)
        self.r2_enable_pub = self.create_publisher(Bool, '/robot_2/follow_enable', 10)
        self.r3_enable_pub = self.create_publisher(Bool, '/robot_3/patrol_enable', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Publishers (Agent UI / Telemetry)
        self.event_pub = self.create_publisher(String, '/end_of_term/agent/event', 50)
        self.status_pub = self.create_publisher(String, '/end_of_term/agent/status', 10)

        # Wire actuator hooks into ToolRegistry & stateless ReActAgentEngine
        hooks = RobotActuatorHooks(
            publish_room=self._pub_room,
            publish_room_sequence=self._pub_room_sequence,
            publish_custom_goal=self._pub_custom_goal,
            publish_mode=self._pub_mode,
            publish_controller=lambda c: self.ctrl_pub.publish(String(data=c)),
            publish_planner=lambda p: self.plan_pub.publish(String(data=p)),
            publish_robot2_follow=lambda en: self.r2_enable_pub.publish(Bool(data=bool(en))),
            publish_robot3_patrol=lambda en: self.r3_enable_pub.publish(Bool(data=bool(en))),
            publish_zero_vel=lambda: self.cmd_vel_pub.publish(Twist()),
        )
        self.tools = ToolRegistry(
            world_state=self.world_state,
            hooks=hooks,
            nav_timeout_sec=nav_timeout_sec,
        )
        self.engine = ReActAgentEngine(
            llm_client=self.llm_client,
            world_state=self.world_state,
            tools=self.tools,
            max_steps=max_steps,
            retain_memory=False,  # Always clear previous command context upon completion
        )

        # Subscriptions (World State Perception)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl_pose, 10
        )
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(String, '/end_of_term/status', self._on_nav_status, 10)
        self.create_subscription(Odometry, '/robot_2/odom', self._on_r2_odom, 10)
        self.create_subscription(Bool, '/robot_2/follow_enable', self._on_r2_enable, 10)
        self.create_subscription(Odometry, '/robot_3/odom', self._on_r3_odom, 10)
        self.create_subscription(String, '/robot_3/status', self._on_r3_status, 10)
        self.create_subscription(Bool, '/robot_3/patrol_enable', self._on_r3_enable, 10)
        self.create_subscription(String, '/mode', self._on_mode_override_watch, 10)

        # Subscriptions (Agent Commands & Live Model Switch)
        self.create_subscription(String, '/end_of_term/agent/input', self._on_agent_input, 10)
        self.create_subscription(Bool, '/end_of_term/agent/cancel', self._on_agent_cancel, 10)
        self.create_subscription(String, '/end_of_term/agent/select_model', self._on_select_model, 10)

        # Timers & Background Worker Threads
        self.create_timer(1.0, self._publish_agent_status)
        self._queue_worker = threading.Thread(target=self._queue_worker_loop, daemon=True)
        self._queue_worker.start()

        self._health_thread = threading.Thread(
            target=self._background_startup_and_health,
            args=(warmup_on_start,),
            daemon=True,
        )
        self._health_thread.start()

        self.get_logger().info('====================================================')
        self.get_logger().info(
            f'end_of_term_agent started | provider={provider} | model={model} | url={base_url}'
        )
        self.get_logger().info(
            '  Mode: FIFO Multi-Command Queue + Auto-Clear Context After Every Command'
        )
        self.get_logger().info(
            '  Topics: /end_of_term/agent/input, /end_of_term/agent/cancel, '
            '/end_of_term/agent/select_model, /end_of_term/agent/event, /end_of_term/agent/status'
        )
        self.get_logger().info('====================================================')

    # --- Actuator helpers ---

    def _pub_room(self, room_id: int) -> None:
        self.room_pub.publish(Int32(data=int(room_id)))

    def _pub_room_sequence(self, room_ids) -> None:
        csv = ','.join(str(int(r)) for r in room_ids)
        self.room_seq_pub.publish(String(data=csv))

    def _pub_custom_goal(self, x: float, y: float, yaw: float) -> None:
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        half = float(yaw) * 0.5
        msg.pose.orientation.z = math.sin(half)
        msg.pose.orientation.w = math.cos(half)
        self.custom_goal_pub.publish(msg)

    def _pub_mode(self, mode_char: str) -> None:
        with self._state_lock:
            self._agent_sent_mode_until = time.monotonic() + 0.6
        self.mode_pub.publish(String(data=mode_char))

    # --- Perception callbacks ---

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.world_state.update_leader_pose(p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w), source='amcl')

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.world_state.update_leader_pose(p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w), source='odom')

    def _on_scan(self, scan: LaserScan) -> None:
        ranges = scan.ranges
        n = len(ranges)
        if n == 0:
            return

        def sector_min(start: int, end: int) -> float:
            m = 100.0
            for d in ranges[start:end]:
                if math.isfinite(d) and 0.08 < d < m:
                    m = float(d)
            return m

        cone = max(1, n // 12)
        side = max(1, n // 4)
        front = min(sector_min(0, cone), sector_min(n - cone, n))
        left = sector_min(cone, side)
        right = sector_min(n - side, n - cone)
        self.world_state.update_lidar(front, left, right)

    def _on_nav_status(self, msg: String) -> None:
        self.world_state.update_nav_status_json(msg.data)

    def _on_r2_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.world_state.update_robot2_pose(p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def _on_r2_enable(self, msg: Bool) -> None:
        self.world_state.update_robot2_enabled(msg.data)

    def _on_r3_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.world_state.update_robot3_pose(p.x, p.y, quat_to_yaw(q.x, q.y, q.z, q.w))

    def _on_r3_status(self, msg: String) -> None:
        self.world_state.update_robot3_status_json(msg.data)

    def _on_r3_enable(self, msg: Bool) -> None:
        self.world_state.update_robot3_enabled(msg.data)

    def _on_mode_override_watch(self, msg: String) -> None:
        if not msg.data:
            return
        cmd = msg.data[0].lower()
        if cmd not in ('x', 't'):
            return
        with self._state_lock:
            is_self_sent = time.monotonic() <= self._agent_sent_mode_until
        if is_self_sent:
            return
        # Human triggered E-stop ('x') or manual teleop ('t') -> abort active mission & clear queue
        had_work, dropped = self._cancel_active_and_queue(cancel_nav=False, clear_queue=True)
        if had_work or dropped > 0:
            self.get_logger().warn(
                f'[GUARDRAIL] Human override /mode="{cmd}" aborted active mission & cleared {dropped} queued commands'
            )
            extra = f'，並清空 {dropped} 筆待執行指令' if dropped > 0 else ''
            self._emit_event({
                'mission_id': 'guardrail',
                'timestamp': round(time.time(), 3),
                'type': 'aborted',
                'message': f'偵測到人工接管或急停 (/mode={cmd})，AI 代理人已立即中止任務{extra}',
            })
            self._publish_agent_status()

    # --- Agent State & Queue Helpers ---

    def _set_agent_state(self, state: str, detail: str = '') -> None:
        with self._state_lock:
            self._agent_state = state
            self._agent_detail = detail
        self._publish_agent_status()

    def _emit_event(self, payload: Dict[str, Any]) -> None:
        if payload.get('type') == 'thought' and payload.get('latency_ms'):
            with self._state_lock:
                self._last_latency_ms = int(payload['latency_ms'])
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.event_pub.publish(msg)

    def _cancel_active_and_queue(self, cancel_nav: bool = True, clear_queue: bool = True):
        with self._queue_cond:
            self._cancel_epoch += 1
            dropped = 0
            if clear_queue:
                dropped = len(self._command_queue)
                self._command_queue.clear()
            if self._active_command is not None:
                # Explicit user cancel/estop must NOT be requeued as a model-switch pause
                self._active_command['_interrupted_for_model_switch'] = False
            ev = self._active_cancel_event
            had_active = self._active_command is not None
            if ev is not None:
                ev.set()
            self._queue_cond.notify_all()
        if cancel_nav:
            self._pub_mode('c')
        return had_active, dropped

    def _on_agent_cancel(self, msg: Bool) -> None:
        if not msg.data:
            return
        self.get_logger().warn('[AGENT] Cancel requested on /end_of_term/agent/cancel')
        _had_active, dropped = self._cancel_active_and_queue(cancel_nav=True, clear_queue=True)
        extra = f'並清空 {dropped} 筆佇列指令' if dropped > 0 else ''
        self._emit_event({
            'mission_id': 'cancel',
            'timestamp': round(time.time(), 3),
            'type': 'aborted',
            'message': f'使用者手動中止目前 AI 代理人任務、取消導航{extra}',
        })
        self._set_agent_state('READY', '任務與佇列已中止，待命中')

    def _enqueue_commands(self, commands: List[str], source: str) -> None:
        if not commands:
            return
        added_items: List[Dict[str, str]] = []
        with self._queue_cond:
            was_busy = (self._active_command is not None) or (len(self._command_queue) > 0)
            for cmd in commands:
                item = {
                    'id': uuid.uuid4().hex[:6],
                    'text': cmd,
                    'source': source,
                }
                self._command_queue.append(item)
                added_items.append(item)
            pending_total = len(self._command_queue)
            self._queue_cond.notify_all()

        self.get_logger().info(
            f'[QUEUE] Enqueued {len(added_items)} command(s) ({source}), pending={pending_total}'
        )
        if len(added_items) > 1 or was_busy:
            preview = ' → '.join(f'{i + 1}. {it["text"]}' for i, it in enumerate(added_items))
            self._emit_event({
                'mission_id': 'queue',
                'timestamp': round(time.time(), 3),
                'type': 'system',
                'message': f'📥 已加入指令佇列（{len(added_items)} 筆，依序執行）：{preview}',
            })
        self._publish_agent_status()

    def _on_agent_input(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            return

        source = 'text'
        commands: List[str] = []

        if raw.startswith('{') and raw.endswith('}'):
            try:
                parsed = json.loads(raw)
                if isinstance(parsed, dict):
                    cmd = parsed.get('command')
                    if cmd == 'clear_memory':
                        self.engine.clear_memory()
                        self._emit_event({
                            'mission_id': 'system',
                            'timestamp': round(time.time(), 3),
                            'type': 'system',
                            'message': '已清除模型上下文（本系統已設定每筆指令結束自動清除）',
                        })
                        self._publish_agent_status()
                        return
                    if cmd == 'clear_queue':
                        with self._queue_cond:
                            n = len(self._command_queue)
                            self._command_queue.clear()
                        self._emit_event({
                            'mission_id': 'queue',
                            'timestamp': round(time.time(), 3),
                            'type': 'system',
                            'message': f'🧹 已清空待執行佇列（移除 {n} 筆排隊指令）',
                        })
                        self._publish_agent_status()
                        return
                    if cmd == 'remove_queue_item':
                        target_id = str(parsed.get('id', '')).strip()
                        removed_text = ''
                        with self._queue_cond:
                            new_q: Deque[Dict[str, str]] = deque()
                            for it in self._command_queue:
                                if it['id'] == target_id and not removed_text:
                                    removed_text = it['text']
                                else:
                                    new_q.append(it)
                            self._command_queue = new_q
                        if removed_text:
                            self._emit_event({
                                'mission_id': 'queue',
                                'timestamp': round(time.time(), 3),
                                'type': 'system',
                                'message': f'已從佇列移除待執行指令：{removed_text}',
                            })
                        self._publish_agent_status()
                        return
                    if cmd == 'select_model':
                        target = str(parsed.get('model', '')).strip()
                        if target:
                            self._start_model_switch(target)
                        return
                    if cmd == 'refresh_models':
                        self._start_model_switch('__REFRESH__')
                        return

                    source = str(parsed.get('source', 'text')).strip() or 'text'
                    if isinstance(parsed.get('commands'), list):
                        for entry in parsed['commands']:
                            for sub in split_multi_commands(str(entry)):
                                commands.append(sub)
                    else:
                        text = str(parsed.get('text', '')).strip()
                        commands = split_multi_commands(text)
            except json.JSONDecodeError:
                commands = split_multi_commands(raw)
        else:
            if raw == '__CLEAR_MEMORY__':
                self.engine.clear_memory()
                self._publish_agent_status()
                return
            commands = split_multi_commands(raw)

        if not commands:
            return

        # Safety Fast-Path ALWAYS preempts queue & active mission immediately (<10ms)
        if len(commands) == 1 and detect_safety_fast_path(commands[0]):
            urgent_text = commands[0]
            self.get_logger().warn(f'[SAFETY] Urgent fast-path command received: {urgent_text}')
            self._cancel_active_and_queue(cancel_nav=False, clear_queue=True)
            self.engine.run_mission(
                user_text=urgent_text,
                cancel_event=threading.Event(),
                event_cb=self._emit_event,
                status_cb=self._set_agent_state,
                source=source,
            )
            self._publish_agent_status()
            return

        self._enqueue_commands(commands, source)

    def _queue_worker_loop(self) -> None:
        """Strictly sequential FIFO command consumer; clears LLM context after every command."""
        while not self._shutdown_event.is_set() and rclpy.ok():
            with self._queue_cond:
                while (
                    not self._shutdown_event.is_set()
                    and rclpy.ok()
                    and (not self._command_queue or self._switching_model)
                ):
                    self._queue_cond.wait(timeout=0.5)

                if self._shutdown_event.is_set() or not rclpy.ok():
                    break
                if not self._command_queue or self._switching_model:
                    continue

                item = self._command_queue.popleft()
                cancel_event = threading.Event()
                start_epoch = self._cancel_epoch
                self._active_command = item
                self._active_cancel_event = cancel_event
                remaining_after = len(self._command_queue)

            self.get_logger().info(
                f'[QUEUE] Executing [{item["id"]}] ({item["source"]}): {item["text"]} '
                f'(remaining in queue: {remaining_after})'
            )
            self._publish_agent_status()

            mission_res: Dict[str, Any] = {}

            def _mission_event_cb(ev: Dict[str, Any], _item=item) -> None:
                if ev.get('type') in ('aborted', 'error') and _item.get('_interrupted_for_model_switch'):
                    # Suppress transient abort/error during model swap; task will auto-resume
                    return
                self._emit_event(ev)

            try:
                # Guarantee fresh stateless context before starting this command
                self.engine.clear_memory()
                mission_res = self.engine.run_mission(
                    user_text=item['text'],
                    cancel_event=cancel_event,
                    event_cb=_mission_event_cb,
                    status_cb=self._set_agent_state,
                    source=item['source'],
                    resume_note=str(item.get('resume_note', '')),
                )
            except Exception as exc:
                self.get_logger().error(f'[AGENT] Unhandled error executing [{item["id"]}]: {exc}')
                self._emit_event({
                    'mission_id': item['id'],
                    'timestamp': round(time.time(), 3),
                    'type': 'error',
                    'message': f'代理人執行錯誤：{exc}',
                })
                self._set_agent_state('ERROR', str(exc))
            finally:
                # Always wipe previous command context immediately after execution
                self.engine.clear_memory()
                requeued_for_switch = False
                with self._queue_cond:
                    was_switch_interrupt = bool(item.pop('_interrupted_for_model_switch', False))
                    hard_canceled = (self._cancel_epoch != start_epoch) or self._shutdown_event.is_set()
                    if was_switch_interrupt and not hard_canceled and not mission_res.get('ok'):
                        # Preserve already-succeeded tool steps and push unfinished task back to front
                        done_steps = [
                            f'{s["action"]}({json.dumps(s["args"], ensure_ascii=False)})'
                            for s in (mission_res.get('steps') or [])
                            if isinstance(s, dict) and s.get('observation', {}).get('ok')
                        ]
                        if done_steps:
                            prev_note = str(item.get('resume_note', '')).strip()
                            joined = '、'.join(done_steps)
                            item['resume_note'] = f'{prev_note}、{joined}' if prev_note else joined
                        self._command_queue.appendleft(item)
                        requeued_for_switch = True
                    else:
                        self._completed_count += 1

                    self._active_command = None
                    self._active_cancel_event = None
                    next_count = len(self._command_queue)
                    self._queue_cond.notify_all()

                if requeued_for_switch:
                    self._emit_event({
                        'mission_id': 'model',
                        'timestamp': round(time.time(), 3),
                        'type': 'system',
                        'message': f'⏸️ 因切換模型已暫停未完成任務「{item["text"]}」並保留於佇列首位，切換完成後將以新模型接續完成',
                    })
                    self._publish_agent_status()
                elif next_count > 0 and not cancel_event.is_set() and not self._shutdown_event.is_set():
                    self._emit_event({
                        'mission_id': 'queue',
                        'timestamp': round(time.time(), 3),
                        'type': 'system',
                        'message': f'🧹 已清除上一個指令上下文，接著執行佇列下一筆指令（尚餘 {next_count} 筆）...',
                    })
                    self._publish_agent_status()
                    time.sleep(0.3)
                else:
                    self._publish_agent_status()

    # --- Live Model Hot-Switching ---

    def _on_select_model(self, msg: String) -> None:
        target = msg.data.strip()
        if not target:
            return
        self._start_model_switch(target)

    def _start_model_switch(self, target_model: str) -> None:
        threading.Thread(
            target=self._switch_model_worker,
            args=(target_model,),
            daemon=True,
        ).start()

    def _switch_model_worker(self, target_model: str) -> None:
        with self._model_switch_lock:
            health = self.llm_client.check_health(timeout=4.0)
            available = list(health.get('available_models') or [])
            with self._state_lock:
                self._llm_health = health

            if target_model == '__REFRESH__':
                self._publish_agent_status()
                self._emit_event({
                    'mission_id': 'model',
                    'timestamp': round(time.time(), 3),
                    'type': 'system',
                    'message': f'已重新整理本機 Ollama 模型清單（共 {len(available)} 個）：{", ".join(available) or "無"}',
                })
                return

            if not health.get('online'):
                err = health.get('error', '無法連線至本機語言模型伺服器')
                self._set_agent_state('OFFLINE', err)
                self._emit_event({
                    'mission_id': 'model',
                    'timestamp': round(time.time(), 3),
                    'type': 'error',
                    'message': f'切換模型失敗：{err}',
                })
                return

            if available and target_model not in available:
                prefix_matches = [m for m in available if m.split(':')[0] == target_model]
                if len(prefix_matches) == 1:
                    target_model = prefix_matches[0]
                else:
                    msg = f'找不到模型「{target_model}」（本機可用：{", ".join(available)}）'
                    self.get_logger().warn(f'[MODEL] {msg}')
                    self._emit_event({
                        'mission_id': 'model',
                        'timestamp': round(time.time(), 3),
                        'type': 'error',
                        'message': msg,
                    })
                    self._publish_agent_status()
                    return

            old_model = self.llm_client.model
            if target_model == old_model:
                with self._state_lock:
                    cur_state = self._agent_state
                if cur_state == 'READY':
                    self._emit_event({
                        'mission_id': 'model',
                        'timestamp': round(time.time(), 3),
                        'type': 'system',
                        'message': f'目前已在使用本地模型 {target_model}',
                    })
                    self._publish_agent_status()
                    return

            # Pause queue consumption & gracefully suspend active mission (preserving it at queue front)
            with self._queue_cond:
                self._switching_model = True
                if self._active_command is not None:
                    self._active_command['_interrupted_for_model_switch'] = True
                if self._active_cancel_event is not None:
                    self._active_cancel_event.set()
                self._queue_cond.notify_all()

                # Wait briefly for active worker to unwind & requeue unfinished task before unloading old model
                wait_deadline = time.monotonic() + 5.0
                while self._active_command is not None and time.monotonic() < wait_deadline:
                    self._queue_cond.wait(timeout=0.2)

            try:
                self.get_logger().info(f'[MODEL] Switching local LLM: {old_model} -> {target_model}')
                self._set_agent_state('SWITCHING_MODEL', f'正在切換模型：{old_model} → {target_model}（保留未完成任務並釋放舊模型記憶體）...')
                self._emit_event({
                    'mission_id': 'model',
                    'timestamp': round(time.time(), 3),
                    'type': 'system',
                    'message': f'🔄 正在即時切換本地語言模型：{old_model} → {target_model} ...',
                })

                if old_model and old_model != target_model:
                    self.llm_client.unload(old_model)

                self.llm_client.set_model(target_model)
                new_health = self.llm_client.check_health(timeout=4.0)
                with self._state_lock:
                    self._llm_health = new_health
                    self._last_latency_ms = 0

                self._set_agent_state('WARMING_UP', f'預熱新模型 {target_model} 與系統提示詞快取...')
                try:
                    res = self.llm_client.warmup(system_prompt=SYSTEM_PROMPT)
                    warm_ms = res.get('warmup_ms', 0)
                    self.get_logger().info(f'[MODEL] Switched & warmed {target_model} in {warm_ms} ms')
                    self._set_agent_state('READY', f'已切換至 {target_model}（預熱 {warm_ms} ms）')
                    self._emit_event({
                        'mission_id': 'model',
                        'timestamp': round(time.time(), 3),
                        'type': 'system',
                        'message': f'✅ 模型切換完成：目前使用 {target_model}（預熱 {(warm_ms / 1000.0):.1f}s）',
                    })
                except Exception as exc:
                    self.get_logger().warn(f'[MODEL] Warmup warning for {target_model}: {exc}')
                    self._set_agent_state('READY', f'已切換至 {target_model}')
                    self._emit_event({
                        'mission_id': 'model',
                        'timestamp': round(time.time(), 3),
                        'type': 'system',
                        'message': f'✅ 已切換至 {target_model}（將於首次對話時載入）',
                    })
            finally:
                with self._queue_cond:
                    self._switching_model = False
                    pending_after = len(self._command_queue)
                    self._queue_cond.notify_all()
                if pending_after > 0:
                    self._emit_event({
                        'mission_id': 'model',
                        'timestamp': round(time.time(), 3),
                        'type': 'system',
                        'message': f'▶️ 模型切換就緒，正以 {self.llm_client.model} 自動接續完成未完成之 {pending_after} 筆任務！',
                    })
                    self._publish_agent_status()

    def _background_startup_and_health(self, warmup_on_start: bool) -> None:
        health = self.llm_client.check_health(timeout=4.0)
        with self._state_lock:
            self._llm_health = health

        if health.get('online') and health.get('model_available'):
            if warmup_on_start:
                self._set_agent_state('WARMING_UP', f'預熱本地模型 {self.llm_client.model} 與系統提示詞快取...')
                try:
                    res = self.llm_client.warmup(system_prompt=SYSTEM_PROMPT)
                    self.get_logger().info(
                        f'[AGENT] Model {self.llm_client.model} warmed up in {res["warmup_ms"]} ms'
                    )
                    self._set_agent_state(
                        'READY',
                        f'本地模型 {self.llm_client.model} 已就緒 (預熱 {res["warmup_ms"]} ms)',
                    )
                except Exception as exc:
                    self.get_logger().warn(f'[AGENT] Model warmup skipped: {exc}')
                    self._set_agent_state('READY', f'本地模型 {self.llm_client.model} 可用')
            else:
                self._set_agent_state('READY', f'本地模型 {self.llm_client.model} 已就緒')
        else:
            err = health.get('error', 'Ollama 未連線')
            self.get_logger().warn(f'[AGENT] Local LLM health warning: {err}')
            self._set_agent_state('OFFLINE', err)

        while not self._shutdown_event.is_set() and rclpy.ok():
            time.sleep(15.0)
            if self._shutdown_event.is_set() or not rclpy.ok():
                break
            health = self.llm_client.check_health(timeout=3.0)
            with self._state_lock:
                self._llm_health = health
                if health.get('online') and health.get('model_available'):
                    if self._agent_state == 'OFFLINE':
                        self._agent_state = 'READY'
                        self._agent_detail = f'本地模型 {self.llm_client.model} 已重新連線'
                elif self._agent_state in ('READY', 'INITIALIZING'):
                    self._agent_state = 'OFFLINE'
                    self._agent_detail = health.get('error', '本地模型離線')

    def _publish_agent_status(self) -> None:
        with self._queue_cond:
            active_cmd = (
                {k: v for k, v in self._active_command.items() if not k.startswith('_')}
                if self._active_command
                else None
            )
            pending_list = [
                {k: v for k, v in it.items() if not k.startswith('_')}
                for it in self._command_queue
            ]
            completed = self._completed_count

        with self._state_lock:
            payload = {
                'state': self._agent_state,
                'detail': self._agent_detail,
                'model': self.llm_client.model,
                'provider': self.llm_client.provider,
                'llm_online': bool(self._llm_health.get('online', False)),
                'model_available': bool(self._llm_health.get('model_available', False)),
                'available_models': list(self._llm_health.get('available_models') or []),
                'last_latency_ms': self._last_latency_ms,
                'memory_turns': self.engine.memory_size(),
                'auto_clear_context': True,
                'active_command': active_cmd,
                'queue': pending_list,
                'queue_length': len(pending_list),
                'completed_count': completed,
            }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def shutdown(self) -> None:
        self._shutdown_event.set()
        self._cancel_active_and_queue(cancel_nav=False, clear_queue=True)


def main(args=None):
    rclpy.init(args=args)
    node = EndOfTermAgentNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
