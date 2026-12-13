"""Self-built Plan-and-Execute + Closed-Loop Re-Planning Agent Engine."""

from collections import deque
import json
import re
import threading
import time
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple
import uuid

from .llm_client import LocalLLMClient, LocalLLMError
from .prompts import AGENT_PLAN_SCHEMA, SYSTEM_PROMPT
from .tools import ToolRegistry
from .world_state import WorldState

# Standalone safety commands that bypass the LLM (<10ms latency)
EMERGENCY_STOP_PHRASES = {
    '急停', '緊急停止', '馬上停', '立刻停', '快停', '停下來', '停下', '停止', '煞車', '剎車',
    'stop', 'estop', 'e-stop', 'emergency stop', 'halt',
}
CANCEL_NAV_PHRASES = {
    '取消', '取消導航', '取消任務', '取消目標', '不要去了', '停止導航', 'cancel', 'abort',
}
NON_EMERGENCY_CONTEXT_TOKENS = (
    'robot', 'r2', 'r3', '機器人', '跟隨', '巡航', 'follower', 'patrol', '如果', '然後', '再',
)


def _clean_short_command(text: str) -> str:
    return re.sub(r'[\s！!。\.，,？?、~～]+', ' ', text.strip().lower()).strip()


def split_multi_commands(raw_text: str) -> List[str]:
    """Split multi-command input separated by newlines, semicolons (; / ；), or '||'.

    Preserves single-command sentences intact while stripping optional list prefixes
    such as '1. ', '2、', '- '.
    """
    if not raw_text:
        return []
    parts = re.split(r'(?:\r?\n|[;；]+|\|\|)+', raw_text)
    commands: List[str] = []
    for part in parts:
        cleaned = re.sub(r'^\s*(?:\d+[\.\)、\)]\s*|[-•*]\s+)', '', part).strip()
        if cleaned:
            commands.append(cleaned)
    return commands


def detect_safety_fast_path(user_text: str) -> Optional[str]:
    """Return 'emergency_stop' or 'cancel_navigation' for standalone urgent safety phrases."""
    cleaned = _clean_short_command(user_text)
    if not cleaned or len(cleaned) > 16:
        return None
    compact = cleaned.replace(' ', '')
    if any(tok in compact for tok in NON_EMERGENCY_CONTEXT_TOKENS):
        return None
    if cleaned in EMERGENCY_STOP_PHRASES or compact in EMERGENCY_STOP_PHRASES:
        return 'emergency_stop'
    if cleaned in CANCEL_NAV_PHRASES or compact in CANCEL_NAV_PHRASES:
        return 'cancel_navigation'
    return None


def _normalize_plan(parsed: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Extract normalized list of {action, args} steps from structured model output."""
    raw_plan = parsed.get('plan')
    steps: List[Dict[str, Any]] = []
    if isinstance(raw_plan, list):
        for item in raw_plan:
            if not isinstance(item, dict):
                continue
            act = str(item.get('action', '')).strip()
            if not act or act == 'final_answer':
                continue
            args = item.get('args')
            if not isinstance(args, dict):
                args = {k: v for k, v in item.items() if k not in ('action', 'args')}
            steps.append({'action': act, 'args': args})
    elif parsed.get('action') and parsed.get('action') != 'final_answer':
        # Backward-compat single-action fallback
        act = str(parsed['action']).strip()
        args = parsed.get('args') if isinstance(parsed.get('args'), dict) else {}
        steps.append({'action': act, 'args': args})
    return steps


class ReActAgentEngine:
    """Closed-loop Plan → Execute → Observe → Re-Plan agent running on a local LLM.

    Stateless per command by default (`retain_memory=False`): each command runs with
    a clean, short prompt context and clears all conversation history immediately upon
    completion so small local LLMs stay fast and never suffer cross-command context drift.
    """

    def __init__(
        self,
        llm_client: LocalLLMClient,
        world_state: WorldState,
        tools: ToolRegistry,
        max_steps: int = 8,
        max_memory_turns: int = 0,
        retain_memory: bool = False,
    ):
        self.llm_client = llm_client
        self.world_state = world_state
        self.tools = tools
        self.max_rounds = int(max_steps)
        self.retain_memory = bool(retain_memory)
        self._memory: Deque[Tuple[str, str]] = deque(maxlen=max(0, int(max_memory_turns)))
        self._mem_lock = threading.Lock()

    def clear_memory(self) -> None:
        with self._mem_lock:
            self._memory.clear()

    def memory_size(self) -> int:
        with self._mem_lock:
            return len(self._memory)

    def _remember(self, user_text: str, assistant_reply: str) -> None:
        if not self.retain_memory or self._memory.maxlen == 0:
            self.clear_memory()
            return
        with self._mem_lock:
            self._memory.append((user_text, assistant_reply))

    def _build_initial_messages(self, user_text: str, resume_note: str = '') -> List[Dict[str, str]]:
        messages: List[Dict[str, str]] = [{'role': 'system', 'content': SYSTEM_PROMPT}]
        if self.retain_memory:
            with self._mem_lock:
                for prev_user, prev_reply in self._memory:
                    messages.append({'role': 'user', 'content': prev_user})
                    messages.append({
                        'role': 'assistant',
                        'content': json.dumps(
                            {'thought': '前次任務已完成', 'plan': [], 'reply': prev_reply},
                            ensure_ascii=False,
                        ),
                    })

        state_json = self.world_state.compact_summary()
        resume_line = f'\n續接未完成任務（切換模型前已完成以下步驟，請直接接續剩餘目標勿重複做）：{resume_note}' if resume_note else ''
        messages.append({
            'role': 'user',
            'content': f'指令：{user_text}{resume_line}\n目前狀態：{state_json}',
        })
        return messages

    def run_mission(
        self,
        user_text: str,
        cancel_event: threading.Event,
        event_cb: Optional[Callable[[Dict[str, Any]], None]] = None,
        status_cb: Optional[Callable[[str, str], None]] = None,
        source: str = 'text',
        resume_note: str = '',
    ) -> Dict[str, Any]:
        mission_id = uuid.uuid4().hex[:8]
        t_start = time.monotonic()

        def emit(event_type: str, **fields: Any) -> None:
            if not event_cb:
                return
            event_cb({
                'mission_id': mission_id,
                'timestamp': round(time.time(), 3),
                'type': event_type,
                **fields,
            })

        def set_state(state: str, detail: str = '') -> None:
            if status_cb:
                status_cb(state, detail)

        emit('mission_start', text=user_text, source=source, model=self.llm_client.model)

        # 1. Safety Fast-Path (<10ms, bypasses LLM completely)
        fast_action = detect_safety_fast_path(user_text)
        if fast_action:
            set_state('ACTING', f'安全快速通道：{fast_action}')
            emit(
                'thought',
                step=1,
                thought='偵測到緊急安全指令，跳過 LLM 立即執行安全護欄快速通道',
                plan_preview=[fast_action],
                latency_ms=0,
                fast_path=True,
            )
            emit('tool_call', step=1, action=fast_action, args={}, fast_path=True)
            obs = self.tools.execute(fast_action, {}, cancel_event)
            emit('observation', step=1, action=fast_action, result=obs, fast_path=True)
            reply = obs.get('message', '已執行安全指令')
            self._remember(user_text, reply)
            emit(
                'final_answer',
                step=1,
                reply=reply,
                total_ms=int((time.monotonic() - t_start) * 1000),
                fast_path=True,
            )
            set_state('READY', reply)
            return {'ok': True, 'mission_id': mission_id, 'reply': reply, 'fast_path': True}

        # 1.5 Agent Takeover Interlock: automatically switch to AUTO navigation mode
        # so manual controls (WASD / D-pad / teleop) are locked while the Agent owns the robot.
        if (
            self.world_state.nav_status.get('mode') != 'AUTO'
            or self.world_state.nav_status_updated_at == 0.0
        ):
            self.tools.hooks.publish_mode('o')
            self.world_state.nav_status['mode'] = 'AUTO'
            emit(
                'system',
                message='🤖 代理人接管：已自動切換為 AUTO 導航模式（手動控制已防呆鎖定）',
            )
            time.sleep(0.1)

        # 2. Closed-Loop Plan-and-Execute + Re-Planning Loop
        messages = self._build_initial_messages(user_text, resume_note=resume_note)
        steps_trace: List[Dict[str, Any]] = []
        last_plan_sig: Optional[str] = None
        repeat_count = 0
        nav_failure_count = 0
        tried_algos: List[Tuple[str, str]] = []

        for round_idx in range(1, self.max_rounds + 1):
            if cancel_event.is_set():
                msg = '任務已於規劃階段中止'
                emit('aborted', step=round_idx, message=msg)
                set_state('READY', msg)
                return {'ok': False, 'mission_id': mission_id, 'aborted': True, 'reply': msg, 'steps': steps_trace}

            set_state(
                'THINKING',
                f'Round {round_idx}/{self.max_rounds} 本地模型 ({self.llm_client.model}) 規劃中...',
            )
            try:
                llm_resp = self.llm_client.chat_structured(messages, AGENT_PLAN_SCHEMA)
            except LocalLLMError as exc:
                err_msg = str(exc)
                emit('error', step=round_idx, message=err_msg)
                set_state('ERROR', err_msg)
                return {'ok': False, 'mission_id': mission_id, 'error': err_msg, 'reply': err_msg, 'steps': steps_trace}

            if cancel_event.is_set():
                msg = '任務在等待模型規劃時已被中止'
                emit('aborted', step=round_idx, message=msg)
                set_state('READY', msg)
                return {'ok': False, 'mission_id': mission_id, 'aborted': True, 'reply': msg, 'steps': steps_trace}

            parsed = llm_resp.parsed
            thought = str(parsed.get('thought', '')).strip()
            plan = _normalize_plan(parsed)
            reply_text = str(parsed.get('reply', '')).strip()
            plan_preview = [f'{p["action"]}({json.dumps(p["args"], ensure_ascii=False)})' for p in plan]

            emit(
                'thought',
                step=round_idx,
                thought=thought,
                plan_preview=plan_preview,
                remaining=' → '.join(plan_preview) if plan_preview else '無',
                latency_ms=llm_resp.latency_ms,
                prompt_tokens=llm_resp.prompt_tokens,
                completion_tokens=llm_resp.completion_tokens,
            )

            messages.append({'role': 'assistant', 'content': llm_resp.raw_text})

            # Empty plan means all work is done -> emit grounded final answer and clear context
            if not plan:
                final_reply = reply_text or thought or '任務已完成。'
                self._remember(user_text, final_reply)
                messages.clear()
                total_ms = int((time.monotonic() - t_start) * 1000)
                emit(
                    'final_answer',
                    step=round_idx,
                    reply=final_reply,
                    total_ms=total_ms,
                    steps=len(steps_trace),
                    context_cleared=not self.retain_memory,
                )
                set_state('READY', final_reply)
                return {
                    'ok': True,
                    'mission_id': mission_id,
                    'reply': final_reply,
                    'steps': steps_trace,
                    'total_ms': total_ms,
                    'context_cleared': not self.retain_memory,
                }

            # Anti-loop guardrail
            plan_sig = json.dumps(plan, sort_keys=True, ensure_ascii=False)
            if plan_sig == last_plan_sig:
                repeat_count += 1
            else:
                last_plan_sig = plan_sig
                repeat_count = 0

            if repeat_count >= 2:
                nudge = '系統護欄：你已重複輸出相同計畫，請改換恢復策略或輸出 plan=[] 並在 reply 誠實回報目前狀態。'
                emit('observation', step=round_idx, action='guardrail', result={'ok': False, 'error': nudge})
                messages.append({'role': 'user', 'content': nudge})
                continue

            # Execute plan sequentially with real ROS 2 closed-loop observation;
            # interrupt immediately on any failure, cancellation, or sensing-gated replan.
            round_observations: List[Dict[str, Any]] = []
            had_failure = False
            failed_nav_obs: Optional[Dict[str, Any]] = None
            sensing_replan = False

            for sub_idx, step_item in enumerate(plan, start=1):
                if cancel_event.is_set():
                    msg = '任務執行途中已被使用者中止'
                    emit('aborted', step=round_idx, message=msg)
                    set_state('READY', msg)
                    return {'ok': False, 'mission_id': mission_id, 'aborted': True, 'reply': msg, 'steps': steps_trace}

                action = step_item['action']
                args = step_item['args']
                step_label = f'{round_idx}.{sub_idx}' if len(plan) > 1 else str(round_idx)

                emit('tool_call', step=step_label, action=action, args=args)
                is_nav = action in ('navigate_to_room', 'navigate_room_sequence', 'navigate_to_pose')
                set_state(
                    'WAITING_NAV' if is_nav else 'ACTING',
                    f'Step {step_label}: 執行 {action} {args}',
                )

                def _on_progress(prog: Dict[str, Any], _lbl=step_label, _act=action) -> None:
                    emit('nav_progress', step=_lbl, action=_act, progress=prog)

                obs = self.tools.execute(
                    action=action,
                    step_payload=args,
                    cancel_event=cancel_event,
                    progress_cb=_on_progress if is_nav else None,
                )
                emit('observation', step=step_label, action=action, result=obs)

                entry = {
                    'step': step_label,
                    'action': action,
                    'args': args,
                    'observation': obs,
                }
                steps_trace.append(entry)
                round_observations.append({'action': action, 'args': args, 'result': obs})

                if cancel_event.is_set() or obs.get('nav_result') == 'ABORTED_BY_USER':
                    msg = obs.get('message', '任務已被使用者中止')
                    emit('aborted', step=step_label, message=msg)
                    set_state('READY', msg)
                    return {'ok': False, 'mission_id': mission_id, 'aborted': True, 'reply': msg, 'steps': steps_trace}

                if not obs.get('ok'):
                    had_failure = True
                    if is_nav and obs.get('nav_result') in ('FAILED', 'TIMEOUT'):
                        nav_failure_count += 1
                        failed_nav_obs = obs
                        cur_pair = (
                            str(obs.get('planner') or self.world_state.nav_status.get('planner') or 'AStar'),
                            str(obs.get('controller') or self.world_state.nav_status.get('controller') or 'DWB'),
                        )
                        if cur_pair not in tried_algos:
                            tried_algos.append(cur_pair)
                    # Stop static plan immediately so LLM can observe failure and re-plan!
                    break

                # Sensing-gated execution: never run speculative navigation appended after
                # spatial distance lookup before the LLM reads the real measurement.
                if action == 'find_nearest_room' and sub_idx < len(plan):
                    sensing_replan = True
                    break

            obs_summary = json.dumps(round_observations, ensure_ascii=False, separators=(',', ':'))
            if had_failure:
                if failed_nav_obs is not None and nav_failure_count <= 2:
                    all_combos = [
                        ('AStar', 'DWB'),
                        ('AStar', 'PurePursuit'),
                        ('Dijkstra', 'DWB'),
                        ('Dijkstra', 'PurePursuit'),
                    ]
                    cur_p = str(failed_nav_obs.get('planner') or 'AStar')
                    cur_c = str(failed_nav_obs.get('controller') or 'DWB')
                    # Prefer switching controller first, then an untried (planner, controller) combo
                    untried = [c for c in all_combos if c not in tried_algos]
                    pick = next((c for c in untried if c[1] != cur_c), untried[0] if untried else ('Dijkstra', 'DWB'))
                    next_prompt = (
                        f'本輪導航失敗（第 {nav_failure_count} 次失敗，已中斷後續計畫）：{obs_summary}\n'
                        f'依「導航失敗切換演算法規則」：請先排入 '
                        f'set_navigation_algorithm({{"controller":"{pick[1]}","planner":"{pick[0]}"}}) '
                        f'切換演算法，再重新導航原本失敗的目標！'
                    )
                elif failed_nav_obs is not None and nav_failure_count > 2:
                    tried_str = '、'.join(f'{p}+{c}' for p, c in tried_algos)
                    next_prompt = (
                        f'本輪導航再次失敗（已達切換演算法重試上限，嘗試過：{tried_str}）：{obs_summary}\n'
                        '請停止重試，輸出 plan=[] 並在 reply 誠實說明嘗試過的演算法與無法抵達的原因。'
                    )
                else:
                    next_prompt = (
                        f'本輪執行觀測（含失敗，已中斷後續計畫）：{obs_summary}\n'
                        '請依據失敗原因進行閉環自癒重規劃（若為導航失敗可切換演算法 DWB↔PurePursuit 或 AStar↔Dijkstra 後重試），'
                        '若無法恢復請輸出 plan=[] 並在 reply 說明原因。'
                    )
            elif sensing_replan:
                next_prompt = (
                    f'已完成空間距離感測（已暫停原本猜測的後續導航）：{obs_summary}\n'
                    '請務必根據上述觀測中實際測得的 nearest.room_id 重新排入正確的導航動作！'
                )
            else:
                next_prompt = (
                    f'本輪全部執行完成，觀測結果：{obs_summary}\n'
                    f'請對照原指令「{user_text}」：若尚有需依查詢結果執行的下一步動作請排入 plan；'
                    '若已全部完成請輸出 plan=[] 並在 reply 用繁體中文總結實際結果（含任何交會或調整）。'
                )
            messages.append({'role': 'user', 'content': next_prompt})

        fallback_reply = f'已執行達上限 {self.max_rounds} 輪規劃，任務結束。最後狀態：{self.world_state.nav_status.get("message", "")}'
        self._remember(user_text, fallback_reply)
        messages.clear()
        emit(
            'final_answer',
            step=self.max_rounds,
            reply=fallback_reply,
            total_ms=int((time.monotonic() - t_start) * 1000),
            max_steps_reached=True,
            context_cleared=not self.retain_memory,
        )
        set_state('READY', fallback_reply)
        return {
            'ok': True,
            'mission_id': mission_id,
            'reply': fallback_reply,
            'steps': steps_trace,
            'context_cleared': not self.retain_memory,
        }
