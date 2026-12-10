"""Serve the local browser prototype using the native ST workbench runner."""

import argparse
from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import os
from pathlib import Path
from queue import Empty
import re
import secrets
import webbrowser

if __package__:
    from .client import Runner
else:
    from client import Runner


HERE = Path(__file__).resolve().parent
SOURCE_LIMIT = 65_536
REQUEST_LIMIT = SOURCE_LIMIT * 6 + 256
RUNNER_TIMEOUT = 10
COMMAND = re.compile(
    r"scan (?:[1-9]|[1-5][0-9]|6[0-4])|step|break [0-9]{1,5}"
    r"|io (?:load|unload|start|stop|reset|jam|drop|clear)|setup(?: [0-9]{1,3}){8}"
    r"|layout(?: [0-9]{1,3}){20}|quit"
)
ASSETS = {
    "/": ("demo.html", "text/html"),
    "/demo.css": ("demo.css", "text/css"),
    "/demo.js": ("demo.js", "text/javascript"),
    "/demo_view.js": ("demo_view.js", "text/javascript"),
    "/sample.st": ("demo_sample.st", "text/plain"),
    "/projects/normal-machining.plcopen.json": ("projects/normal-machining.plcopen.json", "application/json"),
    "/projects/clamp-timeout.plcopen.json": ("projects/clamp-timeout.plcopen.json", "application/json"),
    "/projects/travel-limit.plcopen.json": ("projects/travel-limit.plcopen.json", "application/json"),
}


def find_runner():
    executable = "plcopen_st_workbench_runner" + (".exe" if os.name == "nt" else "")
    for build in ("build", "build-sync"):
        folder = HERE.parents[1] / build / "core"
        for config in ("Release", "Debug", "RelWithDebInfo", ""):
            path = folder / config / executable
            if path.is_file():
                return path
    return None


def failure(message, *, state=None):
    reply = {
        "ok": False,
        "diagnostics": [{"line": 0, "column": 0, "message": message}],
    }
    if state is not None:
        reply["state"] = state
    return reply


class DemoServer(HTTPServer):
    """One runner and one request at a time for the local workbench."""

    def __init__(self, port, executable):
        self.runner = None
        self.session = None
        super().__init__(("127.0.0.1", port), DemoHandler)
        self.host = f"127.0.0.1:{self.server_port}"
        self.origin = f"http://{self.host}"
        self.executable = executable

    def close_session(self):
        runner, self.runner = self.runner, None
        self.session = None
        if runner is not None:
            runner.close()
            runner.process.wait(timeout=RUNNER_TIMEOUT)

    def server_close(self):
        try:
            self.close_session()
        finally:
            super().server_close()

    def run_native(self, *, source=None, command=None):
        try:
            if source is not None:
                self.close_session()
                self.runner = Runner(self.executable, source)
            else:
                self.runner.send(command)
            reply = self.runner.replies.get(timeout=RUNNER_TIMEOUT)
            if reply is None:
                raise OSError("runner closed its output")
        except (OSError, ValueError, Empty):
            self.close_session()
            return 503, failure("本机 PLCopen 运行器无响应，请重新编译。", state="fault")

        if source is not None:
            if reply["ok"]:
                self.session = secrets.token_urlsafe(24)
                reply["session"] = self.session
            else:
                self.close_session()
        elif command == "quit":
            self.close_session()
        return 200, reply


class DemoHandler(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(5)
        super().setup()

    def log_message(self, _format, *_args):
        pass

    def send_bytes(self, status, body, content_type):
        self.send_response(status)
        self.send_header("Content-Type", f"{content_type}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.end_headers()
        self.wfile.write(body)

    def send_json(self, status, payload):
        body = json.dumps(payload, ensure_ascii=True, separators=(",", ":")).encode()
        self.send_bytes(status, body, "application/json")

    def do_GET(self):
        if self.headers.get_all("Host") != [self.server.host]:
            self.send_json(403, failure("请使用工作台显示的本机地址。"))
            return
        asset = ASSETS.get(self.path)
        if asset is None or not (path := HERE / asset[0]).is_file():
            self.send_json(404, failure("未找到工作台资源。"))
            return
        self.send_bytes(200, path.read_bytes(), asset[1])

    def read_json(self):
        lengths = self.headers.get_all("Content-Length", [])
        if self.headers.get("Transfer-Encoding") or len(lengths) != 1:
            raise ValueError("需要限定长度的 JSON 请求。")
        length = lengths[0]
        if not length.isascii() or not length.isdecimal() or len(length) > 6:
            raise ValueError("请求长度无效。")
        size = int(length)
        if not 0 < size <= REQUEST_LIMIT:
            raise ValueError("请求超出工作台容量。")
        body = self.rfile.read(size)
        if len(body) != size:
            raise ValueError("请求未完整发送。")
        try:
            value = json.loads(body.decode("utf-8"))
        except (ValueError, RecursionError) as exc:
            raise ValueError("需要 UTF-8 JSON 请求。") from exc
        if not isinstance(value, dict):
            raise ValueError("请求必须为 JSON 对象。")
        return value

    def do_POST(self):
        if (self.headers.get_all("Host") != [self.server.host]
                or self.headers.get_all("Origin") != [self.server.origin]):
            self.send_json(403, failure("工作台只接受本机页面发起的请求。"))
            return
        if self.headers.get_content_type() != "application/json":
            self.send_json(415, failure("请求需使用 application/json。"))
            return
        try:
            payload = self.read_json()
        except ValueError as exc:
            self.send_json(400, failure(str(exc)))
            return

        if self.path == "/api/compile":
            source = payload.get("source")
            try:
                size = len(source.encode("utf-8")) if isinstance(source, str) else -1
            except UnicodeError:
                size = -1
            if not 0 <= size <= SOURCE_LIMIT:
                self.send_json(400, failure("ST 源码必须为 UTF-8 文本，最长 64 KiB。"))
                return
            self.send_json(*self.server.run_native(source=source))
            return

        if self.path == "/api/command":
            command = payload.get("command")
            if not isinstance(command, str) or COMMAND.fullmatch(command) is None:
                self.send_json(400, failure("调试命令无效。"))
                return
            if self.server.session is None or payload.get("session") != self.server.session:
                self.send_json(409, failure("调试会话已关闭，请重新编译。", state="closed"))
                return
            self.send_json(*self.server.run_native(command=command))
            return

        self.send_json(404, failure("未找到工作台接口。"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runner", type=Path, help="Path to plcopen_st_workbench_runner")
    parser.add_argument("--port", type=int, default=8765, help="Loopback port; 0 selects an available port")
    parser.add_argument("--open", action="store_true", help="Open the demo in the default browser")
    args = parser.parse_args()
    if not 0 <= args.port <= 65_535:
        parser.error("--port must be between 0 and 65535.")
    executable = args.runner.resolve() if args.runner else find_runner()
    if executable is None or not executable.is_file():
        parser.error("Build plcopen_st_workbench_runner or pass its path with --runner.")
    with DemoServer(args.port, executable) as server:
        url = f"{server.origin}/"
        print(url, flush=True)
        if args.open:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
