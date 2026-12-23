"""The control app: a small local web server in front of an Arm."""
import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .arm import ArmError, Stopped, check_program

WEB = Path(__file__).with_name("web")
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml"}
NAME = re.compile(r"[\w][\w \-]{0,59}")


class App:
    def __init__(self, connect, folder=None):
        self.connect = connect
        self.arm = connect()
        self.folder = Path(folder or Path.home() / ".armctl" / "programs")
        self.message = {"id": 0, "text": ""}

    # ---- answers for the page ----
    def config(self):
        r = self.arm.robot
        return {"geometry": r.geometry, "base_radius": r.safety["base_radius"],
                "joints": [{"name": j.name, "min": j.lo, "max": j.hi} for j in r.joints],
                "home": r.home, "simulated": hasattr(self.arm, "sim")}

    def state(self):
        a = self.arm
        q = a.joints()
        p = a.kin.pose(q)
        return {"status": a.status, "activity": a.activity, "joints": q, "step": a.step,
                "tip": {k: getattr(p, k) for k in ("x", "y", "z", "tilt", "roll")},
                "grip": a.grip_percent, "reason": a.link.error or a.link.alarm, "message": self.message}

    def programs(self):
        return sorted(f.stem for f in self.folder.glob("*.json"))

    # ---- actions ----
    def start(self, f, *args):
        """Run a move in the background. Its failure shows up as a message in the state."""
        def run():
            try:
                f(*args)
            except Stopped as e:
                if str(e) != "Stopped":     # they pressed stop, so there is nothing to explain
                    self.say(str(e))
            except ArmError as e:
                self.say(str(e))
        t = threading.Thread(target=run, daemon=True)
        t.start()
        while t.is_alive() and self.arm.activity is None:
            time.sleep(0.002)               # so a release that follows finds the jog running

    def say(self, text):
        self.message = {"id": self.message["id"] + 1, "text": text}

    def do(self, action, d):
        a = self.arm
        if action == "stop":
            a.stop()
        elif action == "resume":
            a.resume()
        elif action == "hold":
            a.hold()
        elif action == "release":
            a.release()
        elif action == "home":
            self.start(a.home, d.get("rested") is True)
        elif action == "park":
            self.start(a.park)
        elif action == "grip":
            self.start(a.grip, float(d["value"]))
        elif action == "jog_joint":
            joint = int(d["joint"])
            if not 0 <= joint < len(a.robot.joints):
                raise ValueError("joint")
            self.start(a.jog_joint, joint, 1 if d["direction"] > 0 else -1, float(d["speed"]))
        elif action == "jog_line":
            if d["axis"] not in ("x", "y", "z", "tilt", "roll"):
                raise ValueError("axis")
            self.start(a.jog_line, d["axis"], 1 if d["direction"] > 0 else -1, float(d["speed"]))
        elif action == "move":
            steps = [{"kind": "line" if d.get("line") else "move", "joints": d["joints"]}]
            check_program(steps)
            if d.get("line"):
                self.start(a.move_line, a.kin.pose(d["joints"]), float(d["speed"]))
            else:
                self.start(a.move_joints, d["joints"], float(d["speed"]))
        elif action == "play":
            check_program(d["steps"])
            self.start(a.play, d["steps"], int(d["loops"]), float(d["speed"]))
        elif action == "save":
            check_program(d["steps"])
            f = self.file(d["name"])
            f.parent.mkdir(parents=True, exist_ok=True)
            tmp = f.with_suffix(".tmp")
            tmp.write_text(json.dumps(d["steps"], indent=1))
            tmp.replace(f)
        elif action == "delete":
            self.file(d["name"]).unlink(missing_ok=True)
        elif action == "reconnect":
            if a.status != "offline":
                raise ArmError("The arm is still connected")
            self.arm = self.connect()
        else:
            return False
        return True

    def file(self, name):
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ArmError("Use letters, numbers, spaces and dashes for the name, 60 characters at most")
        return self.folder / f"{name}.json"


def make_server(app, port):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def reply(self, code, body, kind="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(data)

        def ours(self):
            """Refuse other websites open in the same browser: this moves a real machine."""
            here = {f"{h}:{self.server.server_port}" for h in ("localhost", "127.0.0.1")}
            origin = self.headers.get("Origin")
            if self.headers.get("Host") in here and (origin is None or origin.removeprefix("http://") in here):
                return True
            self.reply(403, {"error": "Open the app at http://localhost:%d" % self.server.server_port})
            return False

        def do_GET(self):
            if not self.ours():
                return
            path = self.path.partition("?")[0]
            if path == "/api/state":
                return self.reply(200, app.state())
            if path == "/api/config":
                return self.reply(200, app.config())
            if path == "/api/programs":
                return self.reply(200, app.programs())
            if path.startswith("/api/programs/"):
                from urllib.parse import unquote
                try:
                    return self.reply(200, app.file(unquote(path[14:])).read_bytes())
                except (ArmError, OSError):
                    return self.reply(404, {"error": "No such program"})
            f = (WEB / (path.lstrip("/") or "index.html")).resolve()
            if f.is_file() and f.is_relative_to(WEB.resolve()):
                return self.reply(200, f.read_bytes(), TYPES.get(f.suffix, "text/plain"))
            self.reply(404, {"error": "Not found"})

        def do_POST(self):
            size = int(self.headers.get("Content-Length") or 0)
            if size > 1_000_000:
                self.close_connection = True
                return self.reply(413, {"error": "Too large"})
            raw = self.rfile.read(size)
            if not self.ours():
                return
            if self.headers.get("Content-Type") != "application/json":
                return self.reply(415, {"error": "Send JSON"})
            try:
                data = json.loads(raw or b"{}")
                known = isinstance(data, dict) and app.do(self.path.removeprefix("/api/"), data)
            except ArmError as e:
                return self.reply(409, {"error": str(e)})
            except (KeyError, ValueError, TypeError, OverflowError) as e:
                return self.reply(400, {"error": f"Bad request: {e}"})
            self.reply(200 if known else 404, {})

    ThreadingHTTPServer.daemon_threads = True
    return ThreadingHTTPServer(("127.0.0.1", port), Handler)
