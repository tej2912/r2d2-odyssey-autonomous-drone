"""Read-only status and live camera on a private link. No remote control endpoints."""
import json
import threading
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from time import monotonic


def serve(io, bind):
    page = Path(__file__).with_name("station.html").read_bytes()
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                mime, data = "text/html", page
            elif self.path == "/frame":
                stamp, data = io.samples.get("jpeg", (-10,b""))
                if monotonic()-stamp > 1:
                    return self.send_error(503)
                mime = "image/jpeg"
            elif self.path == "/state":
                mime = "application/json"
                data = json.dumps(dict(io.state, stale=monotonic()-getattr(io,"updated",-10) > .8)).encode()
            else:
                return self.send_error(404)
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        def log_message(self, *args):
            pass
    server = ThreadingHTTPServer((bind, 8080), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
