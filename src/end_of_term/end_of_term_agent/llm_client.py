"""Zero-dependency HTTP client for Local LLMs (Ollama Structured Output & OpenAI-compatible)."""

from dataclasses import dataclass
import json
import re
import time
from typing import Any, Dict, List, Optional
from urllib import error as url_error
from urllib import request as url_request


@dataclass
class LLMResponse:
    parsed: Dict[str, Any]
    raw_text: str
    latency_ms: int
    prompt_tokens: int
    completion_tokens: int
    model: str


class LocalLLMError(RuntimeError):
    """Raised when the local LLM backend is unreachable or returns invalid output."""


class LocalLLMClient:
    """Client supporting Ollama native /api/chat (with JSON Schema GBNF constraints)
    and OpenAI-compatible /v1/chat/completions endpoints (llama-server, vLLM, LM Studio).
    """

    def __init__(
        self,
        base_url: str = 'http://127.0.0.1:11434',
        model: str = 'gemma3:4b',
        provider: str = 'ollama',
        temperature: float = 0.1,
        num_ctx: int = 4096,
        num_predict: int = 512,
        repeat_penalty: float = 1.15,
        keep_alive: str = '15m',
        timeout_sec: float = 180.0,
        api_key: str = '',
    ):
        self.base_url = base_url.rstrip('/')
        self.model = model
        self.provider = provider.strip().lower()
        self.temperature = float(temperature)
        self.num_ctx = int(num_ctx)
        self.num_predict = int(num_predict)
        self.repeat_penalty = float(repeat_penalty)
        self.keep_alive = keep_alive
        self.timeout_sec = float(timeout_sec)
        self.api_key = api_key

    def _http_json(
        self,
        url: str,
        payload: Optional[Dict[str, Any]] = None,
        timeout: Optional[float] = None,
    ) -> Dict[str, Any]:
        headers = {'Content-Type': 'application/json'}
        if self.api_key:
            headers['Authorization'] = f'Bearer {self.api_key}'

        data = None
        method = 'GET'
        if payload is not None:
            data = json.dumps(payload, ensure_ascii=False).encode('utf-8')
            method = 'POST'

        req = url_request.Request(url, data=data, headers=headers, method=method)
        try:
            with url_request.urlopen(req, timeout=timeout or self.timeout_sec) as resp:
                body = resp.read().decode('utf-8', errors='replace')
                return json.loads(body)
        except url_error.HTTPError as exc:
            detail = ''
            try:
                detail = exc.read().decode('utf-8', errors='replace')[:300]
            except Exception:
                pass
            raise LocalLLMError(f'HTTP {exc.code} from {url}: {detail}') from exc
        except url_error.URLError as exc:
            raise LocalLLMError(
                f'無法連線至本地語言模型伺服器 ({self.base_url})：{exc.reason}。請確認已啟動 ollama serve。'
            ) from exc
        except TimeoutError as exc:
            raise LocalLLMError(f'本地語言模型推論逾時 ({timeout or self.timeout_sec:.0f}s)') from exc
        except json.JSONDecodeError as exc:
            raise LocalLLMError(f'模型伺服器回傳非合法 JSON：{exc}') from exc

    def check_health(self, timeout: float = 3.0) -> Dict[str, Any]:
        """Check whether the local LLM backend is reachable and target model exists."""
        if self.provider == 'ollama':
            try:
                data = self._http_json(f'{self.base_url}/api/tags', payload=None, timeout=timeout)
                models = [m.get('name', '') for m in data.get('models', []) if isinstance(m, dict)]
                model_found = any(
                    m == self.model or m.split(':')[0] == self.model
                    for m in models
                )
                return {
                    'online': True,
                    'provider': 'ollama',
                    'base_url': self.base_url,
                    'model': self.model,
                    'model_available': model_found,
                    'available_models': models,
                    'error': '' if model_found else f'模型 {self.model} 尚未下載 (可用: {models})',
                }
            except LocalLLMError as exc:
                return {
                    'online': False,
                    'provider': 'ollama',
                    'base_url': self.base_url,
                    'model': self.model,
                    'model_available': False,
                    'available_models': [],
                    'error': str(exc),
                }

        # OpenAI-compatible backend health check
        try:
            data = self._http_json(f'{self.base_url}/v1/models', payload=None, timeout=timeout)
            models = [m.get('id', '') for m in data.get('data', []) if isinstance(m, dict)]
            return {
                'online': True,
                'provider': 'openai_compat',
                'base_url': self.base_url,
                'model': self.model,
                'model_available': (not models) or (self.model in models),
                'available_models': models,
                'error': '',
            }
        except LocalLLMError as exc:
            return {
                'online': False,
                'provider': 'openai_compat',
                'base_url': self.base_url,
                'model': self.model,
                'model_available': False,
                'available_models': [],
                'error': str(exc),
            }

    def set_model(self, new_model: str) -> str:
        """Switch the active model name and return the previous model name."""
        old_model = self.model
        self.model = new_model.strip()
        return old_model

    def unload(self, model_name: Optional[str] = None) -> bool:
        """Ask Ollama to immediately evict a model from RAM before loading another."""
        if self.provider != 'ollama':
            return False
        target = (model_name or self.model).strip()
        if not target:
            return False
        try:
            self._http_json(
                f'{self.base_url}/api/chat',
                payload={'model': target, 'keep_alive': 0, 'messages': []},
                timeout=10.0,
            )
            return True
        except LocalLLMError:
            return False

    def warmup(self, system_prompt: Optional[str] = None) -> Dict[str, Any]:
        """Pre-load the local model & cache the system prompt KV-cache in RAM."""
        t0 = time.monotonic()
        msgs: List[Dict[str, str]] = []
        if system_prompt:
            msgs.append({'role': 'system', 'content': system_prompt})
        msgs.append({'role': 'user', 'content': 'ready?'})

        if self.provider == 'ollama':
            payload = {
                'model': self.model,
                'stream': False,
                'keep_alive': self.keep_alive,
                'options': {'num_predict': 1, 'num_ctx': self.num_ctx},
                'messages': msgs,
            }
            self._http_json(f'{self.base_url}/api/chat', payload=payload, timeout=90.0)
        else:
            payload = {
                'model': self.model,
                'max_tokens': 1,
                'messages': msgs,
            }
            self._http_json(f'{self.base_url}/v1/chat/completions', payload=payload, timeout=90.0)
        return {'ok': True, 'warmup_ms': int((time.monotonic() - t0) * 1000)}

    @staticmethod
    def _extract_json_object(raw_text: str) -> Dict[str, Any]:
        text = raw_text.strip()
        # Strip markdown fences if an OpenAI-compat model wrapped JSON in ```json ... ```
        fence_match = re.search(r'```(?:json)?\s*(\{.*?\})\s*```', text, flags=re.DOTALL)
        if fence_match:
            text = fence_match.group(1).strip()

        try:
            obj = json.loads(text)
            if isinstance(obj, dict):
                return obj
        except json.JSONDecodeError:
            pass

        # Fallback: locate outermost {...}
        start = text.find('{')
        end = text.rfind('}')
        if start != -1 and end != -1 and end > start:
            candidate = text[start : end + 1]
            try:
                obj = json.loads(candidate)
                if isinstance(obj, dict):
                    return obj
            except json.JSONDecodeError:
                pass

        raise LocalLLMError(f'無法解析模型輸出的 JSON：{raw_text[:240]}')

    def chat_structured(
        self,
        messages: List[Dict[str, str]],
        json_schema: Dict[str, Any],
    ) -> LLMResponse:
        """Send messages and return a grammar-constrained JSON response."""
        t0 = time.monotonic()

        if self.provider == 'ollama':
            payload: Dict[str, Any] = {
                'model': self.model,
                'stream': False,
                'keep_alive': self.keep_alive,
                'format': json_schema,
                'options': {
                    'temperature': self.temperature,
                    'repeat_penalty': self.repeat_penalty,
                    'num_ctx': self.num_ctx,
                    'num_predict': self.num_predict,
                },
                'messages': messages,
            }
            data = self._http_json(f'{self.base_url}/api/chat', payload=payload)
            raw_text = str(data.get('message', {}).get('content', '')).strip()
            prompt_tokens = int(data.get('prompt_eval_count', 0) or 0)
            completion_tokens = int(data.get('eval_count', 0) or 0)
        else:
            payload = {
                'model': self.model,
                'temperature': self.temperature,
                'max_tokens': self.num_predict,
                'response_format': {'type': 'json_object'},
                'messages': messages,
            }
            data = self._http_json(f'{self.base_url}/v1/chat/completions', payload=payload)
            choices = data.get('choices') or []
            if not choices:
                raise LocalLLMError('OpenAI-compatible backend returned empty choices')
            raw_text = str(choices[0].get('message', {}).get('content', '')).strip()
            usage = data.get('usage') or {}
            prompt_tokens = int(usage.get('prompt_tokens', 0) or 0)
            completion_tokens = int(usage.get('completion_tokens', 0) or 0)

        latency_ms = int((time.monotonic() - t0) * 1000)
        parsed = self._extract_json_object(raw_text)
        return LLMResponse(
            parsed=parsed,
            raw_text=raw_text,
            latency_ms=latency_ms,
            prompt_tokens=prompt_tokens,
            completion_tokens=completion_tokens,
            model=self.model,
        )
