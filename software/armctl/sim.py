"""A stand-in for the board: speaks FluidNC's protocol over TCP and moves a pretend arm.

It copies the behaviour the control software depends on (queueing, jog cancel, the
stop button, soft limits, homing, alarms). It has no acceleration, loads or missed steps.
"""
import re
import socket
import threading
import time
from collections import deque
from math import sqrt

from .config import AXES

WORD = re.compile(r"([A-Z])(-?\d*\.?\d+)")


class Simulator:
    QUEUE = 32

    def __init__(self, robot, speedup=1.0, rested=True):
        self.robot, self.speedup = robot, speedup
        self.lock = threading.RLock()
        self.space = threading.Condition(self.lock)
        self.pos = list(robot.home) if rested else [0.0] * len(AXES)
        self.state, self.alarm = "Alarm", 14
        self.queue = deque()
        self.grip = 0.0
        self.button = False             # the red stop button
        self.resets = 0
        self.broken_sensor = None       # joint index whose sensor never trips
        self.lines = []                 # every accepted line, for tests
        self.server = socket.create_server(("127.0.0.1", 0))
        self.address = "127.0.0.1:%d" % self.server.getsockname()[1]
        self.running = True
        for f in (self._serve, self._tick):
            threading.Thread(target=f, daemon=True).start()

    def close(self):
        self.running = False
        self.server.close()

    # ---- arm ----
    def _tick(self):
        last = time.monotonic()
        while self.running:
            time.sleep(0.004)
            now = time.monotonic()
            left, last = (now - last) * self.speedup, now
            with self.lock:
                if self.button and self.state in ("Idle", "Jog"):
                    self.queue.clear()
                    self.state = "Door"
                while left > 0 and self.queue and self.state in ("Jog", "Idle"):
                    self.state = "Jog"
                    target, rate = self.queue[0]
                    d = sqrt(sum((a - b) ** 2 for a, b in zip(target, self.pos)))
                    t = d / rate
                    if t <= left:
                        self.pos, left = list(target), left - t
                        self.queue.popleft()
                    else:
                        self.pos = [p + (q - p) * left / t for p, q in zip(self.pos, target)]
                        left = 0
                if self.state == "Jog" and not self.queue:
                    self.state = "Idle"
                self.space.notify_all()

    def press(self, down=True):
        with self.lock:
            self.button = down

    # ---- protocol ----
    def _serve(self):
        while self.running:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            threading.Thread(target=self._client, args=(conn,), daemon=True).start()

    def _client(self, conn):
        todo, ready, out = deque(), threading.Condition(), threading.Lock()

        def say(text):
            try:
                with out:
                    conn.sendall(text.encode() + b"\r\n")
            except OSError:
                pass

        def work():
            while True:
                with ready:
                    ready.wait_for(lambda: todo)
                    line = todo.popleft()
                if line is None:
                    return
                resets = self.resets
                reply = self._run(line, say)
                if resets == self.resets:
                    say(reply)

        threading.Thread(target=work, daemon=True).start()
        say("Grbl 4.1 [FluidNC simulator '$' for help]")
        buf = b""
        while True:
            try:
                data = conn.recv(4096)
            except OSError:
                data = b""
            if not data:
                with ready:
                    todo.append(None)
                    ready.notify()
                return
            for b in data:
                c = bytes([b])
                if c == b"?":
                    say(self._report())
                elif c in (b"!", b"~", b"\x18", b"\x85"):
                    self._realtime(c, say)
                elif c == b"\n":
                    with ready:
                        todo.append(buf.decode().strip())
                        ready.notify()
                    buf = b""
                else:
                    buf += c

    def _report(self):
        with self.lock:
            pos = ",".join(f"{p:.3f}" for p in self.pos)
            state = "Door:1" if self.state == "Door" else self.state
            return f"<{state}|MPos:{pos}|FS:0,0" + ("|Pn:D" if self.button else "") + ">"

    def _realtime(self, c, say):
        with self.lock:
            if c == b"\x85" and self.state == "Jog":
                self.queue.clear()
                self.state = "Idle"
            elif c == b"~" and self.state == "Door" and not self.button:
                self.state = "Idle"
            elif c == b"\x18":
                self.resets += 1
                moving = self.state in ("Jog", "Home")
                self.queue.clear()
                self.grip = 0.0
                if moving:
                    self.alarm = 6 if self.state == "Home" else 3
                    self.state = "Alarm"
                    say(f"ALARM:{self.alarm}")
                say("Grbl 4.1 [FluidNC simulator '$' for help]")

    def _run(self, line, say):
        with self.lock:
            if line == "$H":
                return self._home(say)
            if line.startswith("$J="):
                return self._jog(line)
            if line.startswith("$"):
                return "error:3"
            if self.state in ("Alarm", "Jog", "Door"):
                return "error:9"
            m = re.fullmatch(r"M3 S(\d+)", line)
            if m:
                self.grip = int(m[1]) / 1000
                self.lines.append(line)
                return "ok"
            return "error:20"

    def _jog(self, line):
        if self.state not in ("Idle", "Jog"):
            return "error:8"
        body = line[3:].replace(" ", "")
        if not body.startswith("G53G90"):
            return "error:16"
        words = {k: float(v) for k, v in WORD.findall(body[6:])}
        if words.get("F", 0) <= 0:
            return "error:22"
        target = list(self.queue[-1][0] if self.queue else self.pos)
        for i, a in enumerate(AXES):
            target[i] = words.get(a, target[i])
        for t, j in zip(target, self.robot.joints):
            if not j.lo - 0.001 <= t <= j.hi + 0.001:
                return "error:15"
        resets = self.resets
        # Like the real planner, a line that found the queue full goes in once there is
        # room, even if a cancel emptied the queue in the meantime.
        self.space.wait_for(lambda: len(self.queue) < self.QUEUE or resets != self.resets)
        if resets == self.resets:
            self.queue.append((target, words["F"] / 60))
            self.lines.append(line)
        return "ok"

    def _home(self, say):
        if self.state not in ("Idle", "Alarm"):
            return "error:8"
        self.state, resets = "Home", self.resets
        for i, j in sorted(enumerate(self.robot.joints), key=lambda p: p[1].home_order):
            t = 0.1 + abs(self.pos[i] - j.home_angle) / j.home_speed
            if self.space.wait_for(lambda: resets != self.resets, t / self.speedup):
                return ""
            if i == self.broken_sensor:
                self.state, self.alarm = "Alarm", 9
                self.resets += 1        # the alarm is the answer; no ok follows
                say("ALARM:9")
                return ""
            self.pos[i] = j.home_angle
        self.state = "Idle"
        return "ok"
