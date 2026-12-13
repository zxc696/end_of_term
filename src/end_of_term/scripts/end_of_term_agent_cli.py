#!/usr/bin/env python3
"""Interactive terminal CLI for talking to end_of_term_agent over ROS 2 topics."""

import json
import sys
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

BANNER = """
================================================================
  end_of_term AI Agent 互動指令終端機 (gemma3:4b / llama3.2:3b)
================================================================
  直接輸入單一或多筆自然語言任務（可用分號 ; / ； 一次輸入多筆照順序執行）：
    範例 1: 幫我去吃飯的地方，順便換成 Pure Pursuit
    範例 2: 暫停 Robot 2；去左上臥室；去中央書房；回客廳起點並恢復 Robot 2
    範例 3: 執行中再輸入下一筆指令會自動排隊，且每筆完成後自動清除上下文
  特殊指令:
    /models          : 查看本機可用模型並重新整理清單
    /model <名稱/編號>: 即時切換模型 (例如 /model llama3.2:3b 或 /model gemma3:4b)
    /queue           : 查看目前執行中與待執行佇列
    /clear           : 清空待執行佇列
    /cancel          : 立即中止目前任務、清空佇列並取消導航
    /status          : 顯示目前代理人與模型狀態
    /quit            : 離開 CLI
================================================================
"""


class AgentCliNode(Node):
    def __init__(self):
        super().__init__('end_of_term_agent_cli')
        self.input_pub = self.create_publisher(String, '/end_of_term/agent/input', 10)
        self.cancel_pub = self.create_publisher(Bool, '/end_of_term/agent/cancel', 10)
        self.model_pub = self.create_publisher(String, '/end_of_term/agent/select_model', 10)
        self.latest_status = {}

        self.create_subscription(String, '/end_of_term/agent/event', self._on_event, 50)
        self.create_subscription(String, '/end_of_term/agent/status', self._on_status, 10)

    def _on_status(self, msg: String) -> None:
        try:
            self.latest_status = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _on_event(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        etype = ev.get('type')
        step = ev.get('step', '')
        if etype == 'mission_start':
            print(f'\n[任務開始] ({ev.get("source", "text")}) {ev.get("text", "")}', flush=True)
        elif etype == 'thought':
            lat = ev.get('latency_ms', 0)
            tag = '⚡快速通道' if ev.get('fast_path') else f'{lat}ms'
            rem = ev.get('remaining', '')
            rem_str = f' | 剩餘: {rem}' if rem and rem != '無' else ''
            print(f'  💭 [Step {step} · {tag}] 思考: {ev.get("thought", "")}{rem_str}', flush=True)
        elif etype == 'tool_call':
            print(f'  🛠️  [Step {step}] 工具: {ev.get("action")} {json.dumps(ev.get("args", {}), ensure_ascii=False)}', flush=True)
        elif etype == 'nav_progress':
            p = ev.get('progress', {})
            meet = ' ⚠️與R3交會' if p.get('meeting_detected') else ''
            print(
                f'  🧭 [導航中] {p.get("room_name", "")} 剩餘 {p.get("distance_remaining_m", 0):.2f}m ({p.get("elapsed_sec", 0):.0f}s){meet}',
                flush=True,
            )
        elif etype == 'observation':
            res = ev.get('result', {})
            ok = '✅' if res.get('ok') else '❌'
            summary = res.get('message') or res.get('error') or json.dumps(res, ensure_ascii=False)[:140]
            print(f'  📡 [Step {step} 觀測 {ok}] {summary}', flush=True)
        elif etype == 'final_answer':
            print(f'\n🤖 [代理人回覆 · {ev.get("total_ms", 0)}ms]\n{ev.get("reply", "")}\n', flush=True)
            print('Agent> ', end='', flush=True)
        elif etype == 'aborted':
            print(f'\n⏹ [任務中止] {ev.get("message", "")}\n', flush=True)
            print('Agent> ', end='', flush=True)
        elif etype == 'error':
            print(f'\n❗ [錯誤] {ev.get("message", "")}\n', flush=True)
            print('Agent> ', end='', flush=True)
        elif etype == 'system':
            print(f'\nℹ️  [系統] {ev.get("message", "")}\n', flush=True)
            print('Agent> ', end='', flush=True)


def main():
    rclpy.init()
    node = AgentCliNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print(BANNER, flush=True)
    try:
        while rclpy.ok():
            try:
                line = input('Agent> ').strip()
            except EOFError:
                break
            if not line:
                continue
            if line in ('/quit', '/exit', 'quit', 'exit'):
                break
            if line == '/cancel':
                node.cancel_pub.publish(Bool(data=True))
                continue
            if line == '/clear':
                node.input_pub.publish(String(data=json.dumps({'command': 'clear_queue'})))
                continue
            if line == '/queue':
                act = node.latest_status.get('active_command')
                q = node.latest_status.get('queue') or []
                print(f'執行中：{act["text"] if act else "（無）"}', flush=True)
                if not q:
                    print('待執行佇列：（空）', flush=True)
                else:
                    for idx, item in enumerate(q, start=1):
                        print(f'  [{idx}] {item.get("text", "")}', flush=True)
                continue
            if line == '/status':
                print(json.dumps(node.latest_status, ensure_ascii=False, indent=2), flush=True)
                continue
            if line == '/models':
                models = node.latest_status.get('available_models') or []
                cur = node.latest_status.get('model', '--')
                print(f'目前模型：{cur}', flush=True)
                for idx, m in enumerate(models, start=1):
                    mark = ' *' if m == cur else ''
                    print(f'  [{idx}] {m}{mark}', flush=True)
                node.model_pub.publish(String(data='__REFRESH__'))
                continue
            if line.startswith('/model '):
                arg = line.split(None, 1)[1].strip()
                models = node.latest_status.get('available_models') or []
                if arg.isdigit():
                    idx = int(arg) - 1
                    if 0 <= idx < len(models):
                        arg = models[idx]
                node.model_pub.publish(String(data=arg))
                continue

            payload = json.dumps({'text': line, 'source': 'cli'}, ensure_ascii=False)
            node.input_pub.publish(String(data=payload))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print('\n[end_of_term_agent_cli] Stopped.')


if __name__ == '__main__':
    main()
