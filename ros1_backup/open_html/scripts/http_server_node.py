#!/usr/bin/env python3
import argparse
import os
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--dir", type=str, default=".")
    parser.add_argument("--bind", type=str, default="127.0.0.1")

    # 重要：忽略 roslaunch 追加的 __name:= / __log:= 等參數
    args, _unknown = parser.parse_known_args()

    os.chdir(args.dir)
    httpd = ThreadingHTTPServer((args.bind, args.port), SimpleHTTPRequestHandler)
    print(f"[http_server_node] Serving {args.dir} at http://{args.bind}:{args.port}")
    httpd.serve_forever()

if __name__ == "__main__":
    main()
