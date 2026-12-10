#!/usr/bin/env python3
"""HTTP static file server for the end_of_term Web-based HMI Dashboard."""

import argparse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import os
import signal
import sys


class QuietHandler(SimpleHTTPRequestHandler):
    """Serve static assets cleanly with no-cache headers for development."""

    def end_headers(self):
        self.send_header('Cache-Control', 'no-store, must-revalidate')
        super().end_headers()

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
        f'[end_of_term_web_server] Serving "{serve_dir}" at http://{args.bind}:{bound_port}\n'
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
