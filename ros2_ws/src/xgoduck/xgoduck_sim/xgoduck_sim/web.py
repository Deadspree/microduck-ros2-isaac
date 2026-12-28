"""Small local viewer; HTTP threads only exchange immutable snapshots."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from threading import Lock, Thread
import time
from urllib.parse import urlsplit

VIEWS = ("follow", "side", "front", "top")


class BrowserView:
    def __init__(self, host, port):
        self.lock = Lock()
        self.state = {}
        self.updated = self.frame_updated = None
        self.frame = b""
        self.view = "follow"
        page = Path(__file__).with_name("viewer.html").read_bytes()
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def reply(self, code, content, kind):
                self.send_response(code)
                self.send_header("Content-Type", kind)
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                try:
                    self.wfile.write(content)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_GET(self):
                path = urlsplit(self.path).path
                if path == "/":
                    self.reply(200, page, "text/html; charset=utf-8")
                elif path == "/state.json":
                    with owner.lock:
                        state = dict(owner.state)
                        now = time.monotonic()
                        state["age_s"] = None if owner.updated is None else now - owner.updated
                        state["frame_age_s"] = None if owner.frame_updated is None else now - owner.frame_updated
                        state["view"] = owner.view
                    self.reply(200, json.dumps(state, allow_nan=False).encode(), "application/json")
                elif path == "/frame.jpg":
                    with owner.lock:
                        frame = owner.frame
                    self.reply(200 if frame else 503, frame, "image/jpeg")
                else:
                    self.reply(404, b"Not found", "text/plain")

            def do_POST(self):
                if urlsplit(self.path).path != "/camera":
                    self.reply(404, b"Not found", "text/plain")
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 < length <= 128:
                        raise ValueError("Invalid body length")
                    view = json.loads(self.rfile.read(length))["view"]
                    if view not in VIEWS:
                        raise ValueError("Unknown camera")
                except (ValueError, KeyError, TypeError):
                    self.reply(400, b"Expected a named camera", "text/plain")
                    return
                with owner.lock:
                    owner.view = view
                self.reply(200, b"{}", "application/json")

            def log_message(self, *args):
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def camera(self):
        with self.lock:
            return self.view

    def update(self, state, frame=None):
        with self.lock:
            self.state = dict(state)
            self.updated = time.monotonic()
            if frame is not None:
                self.frame = frame
                self.frame_updated = self.updated

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)
