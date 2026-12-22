"""Read-only localhost bridge. Only a single latest frame is retained."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import subprocess
from threading import Lock, Thread
from time import monotonic


class Latest:
    def __init__(self):
        self.lock = Lock()
        self.frame = b"null"
        self.received = 0
        self.state = "waiting"

    def consume(self, child):
        for line in child.stdout:
            with self.lock:
                self.frame, self.received, self.state = line, monotonic(), "running"
        result = child.wait()
        with self.lock:
            self.state = "error" if result else "ended"

    def read(self):
        with self.lock:
            state = self.state
            if state == "running" and monotonic() - self.received > 0.6:
                state = "stale"
            return state, self.frame


class Handler(BaseHTTPRequestHandler):
    assets = {"/": ("index.html", "text/html"), "/view.js": ("view.js", "text/javascript"),
              "/view.css": ("view.css", "text/css")}

    def do_GET(self):
        host = self.headers.get("Host", "").split(":")[0]
        if host not in ("127.0.0.1", "localhost"):
            self.send_error(403)
            return
        if self.path == "/frame":
            state, data = self.server.latest.read()
            mime = "application/json"
        elif self.path in self.assets:
            name, mime = self.assets[self.path]
            data = Path(__file__).with_name(name).read_bytes()
            state = None
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        if state:
            self.send_header("X-Stream", state)
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_request(self, code="-", size="-"):
        if code != 200:
            super().log_request(code, size)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--replay", help="registered stream file; - reads stdin")
    args = parser.parse_args()
    command = [str(args.binary.resolve(strict=True))]
    command.extend(["--replay", args.replay] if args.replay else ["--demo"])
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.latest = Latest()
        with subprocess.Popen(command, stdout=subprocess.PIPE) as child:
            reader = Thread(target=server.latest.consume, args=(child,), daemon=True)
            reader.start()
            print(f"http://127.0.0.1:{server.server_port}/", flush=True)
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass
            finally:
                if child.poll() is None:
                    child.terminate()
                reader.join()


if __name__ == "__main__":
    main()
