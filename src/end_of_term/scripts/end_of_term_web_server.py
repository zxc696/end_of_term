#!/usr/bin/env python3
"""HTTP static file server + optional local STT endpoint for the end_of_term Web HMI Dashboard."""

import argparse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile

_FASTER_WHISPER_MODEL = None


def _detect_stt_backend() -> str:
    for mod_name, label in (
        ('faster_whisper', 'faster_whisper'),
        ('whisper', 'whisper'),
        ('speech_recognition', 'speech_recognition'),
    ):
        try:
            __import__(mod_name)
            return label
        except ImportError:
            continue
    return 'browser_only'


def _convert_to_wav_16k(src_path: str, dst_path: str) -> None:
    ffmpeg = shutil.which('ffmpeg')
    if not ffmpeg:
        raise RuntimeError('系統未安裝 ffmpeg，無法轉換音訊格式')
    proc = subprocess.run(
        [
            ffmpeg, '-y', '-i', src_path,
            '-ac', '1', '-ar', '16000', '-f', 'wav', dst_path,
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        timeout=20,
        check=False,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode('utf-8', errors='replace')[-200:]
        raise RuntimeError(f'ffmpeg 轉檔失敗：{err}')


def _transcribe_wav(wav_path: str, language: str = 'zh') -> str:
    global _FASTER_WHISPER_MODEL
    backend = _detect_stt_backend()

    if backend == 'faster_whisper':
        from faster_whisper import WhisperModel
        if _FASTER_WHISPER_MODEL is None:
            _FASTER_WHISPER_MODEL = WhisperModel('small', device='cpu', compute_type='int8')
        segments, _info = _FASTER_WHISPER_MODEL.transcribe(wav_path, language=language)
        return ''.join(seg.text for seg in segments).strip()

    if backend == 'whisper':
        import whisper
        model = whisper.load_model('small')
        res = model.transcribe(wav_path, language=language)
        return str(res.get('text', '')).strip()

    if backend == 'speech_recognition':
        import speech_recognition as sr
        recognizer = sr.Recognizer()
        with sr.AudioFile(wav_path) as source:
            audio_data = recognizer.record(source)
        return recognizer.recognize_google(audio_data, language='zh-TW').strip()

    raise RuntimeError(
        '本機未安裝離線 STT 套件（faster-whisper / whisper）。'
        '建議使用 Google Chrome 開啟 http://localhost:8088/ 以啟用免安裝中文語音辨識，'
        '或執行 pip3 install faster-whisper 啟用 Firefox 離線語音辨識。'
    )


class QuietHandler(SimpleHTTPRequestHandler):
    """Serve static assets cleanly with no-cache headers plus /api/health and /api/stt."""

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store, must-revalidate')
        super().end_headers()

    def _send_json(self, code: int, payload: dict) -> None:
        raw = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.path.split('?')[0] == '/api/health':
            self._send_json(200, {
                'ok': True,
                'stt_backend': _detect_stt_backend(),
                'ffmpeg': bool(shutil.which('ffmpeg')),
            })
            return
        super().do_GET()

    def do_POST(self):
        if self.path.split('?')[0] != '/api/stt':
            self._send_json(404, {'ok': False, 'error': 'Not Found'})
            return

        content_len = int(self.headers.get('Content-Length', '0') or '0')
        if content_len <= 0 or content_len > 15 * 1024 * 1024:
            self._send_json(400, {'ok': False, 'error': '音訊資料為空或超過 15MB 上限'})
            return

        audio_bytes = self.rfile.read(content_len)
        ctype = (self.headers.get('Content-Type') or 'audio/webm').lower()
        suffix = '.ogg' if 'ogg' in ctype else ('.wav' if 'wav' in ctype else '.webm')

        src_path = ''
        wav_path = ''
        try:
            with tempfile.NamedTemporaryFile(delete=False, suffix=suffix) as tmp_in:
                tmp_in.write(audio_bytes)
                src_path = tmp_in.name

            if suffix == '.wav':
                wav_path = src_path
            else:
                wav_path = src_path + '.wav'
                _convert_to_wav_16k(src_path, wav_path)

            text = _transcribe_wav(wav_path, language='zh')
            self._send_json(200, {'ok': True, 'text': text, 'backend': _detect_stt_backend()})
        except Exception as exc:
            self._send_json(501 if _detect_stt_backend() == 'browser_only' else 500, {
                'ok': False,
                'error': str(exc),
                'backend': _detect_stt_backend(),
            })
        finally:
            for p in (src_path, wav_path):
                if p and os.path.exists(p):
                    try:
                        os.remove(p)
                    except OSError:
                        pass

    def log_message(self, fmt, *args):
        sys.stdout.write('[end_of_term_web_server] ' + (fmt % args) + '\n')
        sys.stdout.flush()


def main():
    parser = argparse.ArgumentParser(description='end_of_term Web HMI HTTP Server')
    parser.add_argument('--port', type=int, default=8088)
    parser.add_argument('--bind', type=str, default='0.0.0.0')
    parser.add_argument('--dir', type=str, default='.')
    args, _unknown = parser.parse_known_args()

    serve_dir = os.path.abspath(args.dir)
    if not os.path.isdir(serve_dir):
        sys.stderr.write(f'[end_of_term_web_server] Directory not found: {serve_dir}\n')
        sys.exit(1)

    os.chdir(serve_dir)
    ThreadingHTTPServer.allow_reuse_address = True
    httpd = None
    bound_port = args.port
    for candidate_port in range(args.port, args.port + 11):
        try:
            httpd = ThreadingHTTPServer((args.bind, candidate_port), QuietHandler)
            bound_port = candidate_port
            break
        except OSError:
            sys.stderr.write(
                f'[end_of_term_web_server] Port {candidate_port} is busy, trying next...\n'
            )
    if httpd is None:
        sys.stderr.write('[end_of_term_web_server] Could not bind any HTTP port.\n')
        sys.exit(1)

    def _shutdown_handler(signum, _frame):
        sys.stdout.write(f'[end_of_term_web_server] Signal {signum} received, shutting down...\n')
        sys.stdout.flush()
        httpd.server_close()
        sys.exit(0)

    signal.signal(signal.SIGINT, _shutdown_handler)
    signal.signal(signal.SIGTERM, _shutdown_handler)

    sys.stdout.write(
        f'[end_of_term_web_server] Serving "{serve_dir}" at http://{args.bind}:{bound_port} '
        f'(STT backend: {_detect_stt_backend()})\n'
    )
    sys.stdout.flush()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        httpd.server_close()


if __name__ == '__main__':
    main()
