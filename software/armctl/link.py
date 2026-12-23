"""Talks to the FluidNC board over USB or Wi-Fi."""
import re
import socket
import threading
import time

from .config import AXES

STATUS = re.compile(r"<([^|>]+)\|(.*)>")
POLL = 0.1          # seconds between status requests
SILENCE = 3.0       # no answer for this long means the connection is gone

ALARMS = {1: "a limit sensor tripped during a move", 2: "a move went past the soft limits",
          3: "it was reset while moving, so its position is no longer known",
          6: "homing was interrupted", 7: "the stop button was pressed during homing",
          8: "a joint did not back off its homing sensor. Check that sensor",
          9: "a homing sensor was not found. Check the sensor, its magnet and the wiring",
          14: "it needs homing"}


class LinkError(Exception):
    """The connection failed."""


class CommandError(Exception):
    """The board refused a command."""


class Interrupted(Exception):
    """A stop, a reset or an alarm ended the command."""


class _Serial:
    def __init__(self, port):
        import serial
        self.s = serial.Serial(baudrate=115200, timeout=0.1, write_timeout=2)
        # Leaving both lines low keeps the ESP32 from rebooting when we connect,
        # which would lose the arm's position.
        self.s.dtr = self.s.rts = False
        self.s.port = port
        self.s.open()

    def read(self):
        return self.s.read(self.s.in_waiting or 1)

    def write(self, data):
        self.s.write(data)

    def close(self):
        self.s.close()


class _Tcp:
    def __init__(self, host, port):
        self.s = socket.create_connection((host, port), timeout=5)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.s.settimeout(0.1)

    def read(self):
        try:
            data = self.s.recv(4096)
        except TimeoutError:
            return b""
        if not data:
            raise OSError("the board closed the connection")
        return data

    def write(self, data):
        self.s.sendall(data)

    def close(self):
        self.s.close()


def open_port(address):
    """`address` is a serial device, or host[:port] for Wi-Fi."""
    if address.startswith("/dev/") or re.fullmatch(r"COM\d+", address, re.I):
        return _Serial(address)
    host, _, port = address.partition(":")
    return _Tcp(host, int(port or 23))


def find_board():
    """The serial device of the only USB board plugged in."""
    from serial.tools import list_ports
    found = [p.device for p in list_ports.comports() if p.vid is not None]
    if len(found) != 1:
        what = "No USB board found" if not found else f"Several USB devices found: {', '.join(found)}"
        raise LinkError(f"{what}. Name one with --connect")
    return found[0]


class Link:
    def __init__(self, port):
        self._port = port
        self._cond = threading.Condition()
        self._send = threading.Lock()       # one command at a time
        self._write = threading.Lock()
        self._reply = None                  # None while waiting, else "ok" or the error text
        self._waiting = False
        self._epoch = 0                     # rises on every reset or alarm
        self._offset = [0.0] * len(AXES)
        self.state = "Connecting"
        self.position = None                # joint angles as the board reports them
        self.pins = ""
        self.alarm = None
        self.reports = 0
        self.error = None
        self.log = []
        self._heard = time.monotonic()
        for f in (self._reader, self._poller):
            threading.Thread(target=f, daemon=True).start()

    # ---- background ----
    def _reader(self):
        buf = b""
        while self.error is None:
            try:
                buf += self._port.read()
            except Exception as e:          # pyserial and sockets raise different types
                return self._fail(str(e))
            *lines, buf = buf.split(b"\n")
            for line in lines:
                self._line(line.decode(errors="replace").strip())

    def _poller(self):
        while self.error is None:
            try:
                self.realtime(b"?")
            except LinkError:
                return
            time.sleep(POLL)
            if time.monotonic() - self._heard > SILENCE:
                return self._fail("the board stopped answering")

    def _fail(self, why):
        with self._cond:
            if self.error is None:
                self.error, self.state = why, "Offline"
                self._epoch += 1
            self._cond.notify_all()
        self._port.close()

    def _line(self, line):
        if not line:
            return
        with self._cond:
            self._heard = time.monotonic()
            m = STATUS.fullmatch(line)
            if m:
                self._status(m[1], m[2])
            elif line == "ok" or line.startswith("error:"):
                if self._waiting and self._reply is None:
                    self._reply = line
            else:
                if line.startswith("ALARM:"):
                    n = int(re.sub(r"\D", "", line) or 0)
                    self.alarm = ALARMS.get(n, f"the board raised alarm {n}")
                    self._epoch += 1
                elif line.startswith("Grbl "):
                    self._epoch += 1
                self.log = (self.log + [line])[-50:]
            self._cond.notify_all()

    def _status(self, state, rest):
        fields = dict(f.partition(":")[::2] for f in rest.split("|"))
        try:
            if "WCO" in fields:
                self._offset = [float(v) for v in fields["WCO"].split(",")][:len(AXES)]
            if "MPos" in fields:
                pos = [float(v) for v in fields["MPos"].split(",")][:len(AXES)]
            else:
                pos = [float(v) + o for v, o in zip(fields["WPos"].split(","), self._offset)]
        except (KeyError, ValueError):
            return                          # a garbled report; another follows in 100 ms
        if len(pos) != len(AXES):
            return
        self.position, self.pins = pos, fields.get("Pn", "")
        self.state = state.partition(":")[0]
        if self.state != "Alarm":
            self.alarm = None
        self.reports += 1

    # ---- used by Arm ----
    def realtime(self, data):
        if self.error:
            raise LinkError(self.error)
        try:
            with self._write:
                self._port.write(data)
        except Exception as e:
            self._fail(str(e))
            raise LinkError(str(e)) from e

    def command(self, line):
        """Send one line and wait for the board to accept it."""
        with self._send:
            with self._cond:
                epoch, self._reply, self._waiting = self._epoch, None, True
            try:
                self.realtime(line.encode() + b"\n")
                with self._cond:
                    self._cond.wait_for(lambda: self._reply or self._epoch != epoch)
                    reply = self._reply
            finally:
                self._waiting = False
            if self.error:
                raise LinkError(self.error)
            if reply is None:
                raise Interrupted(self.alarm or "the board was reset")
            if reply != "ok":
                raise CommandError(f"{line}: {reply}")

    def next_reports(self, n=1, timeout=SILENCE):
        """Wait for n status reports that were asked for after this call."""
        with self._cond:
            goal = self.reports + n + 1     # one may already be on its way
            if not self._cond.wait_for(lambda: self.reports >= goal or self.error, timeout):
                raise LinkError("the board stopped answering")
        if self.error:
            raise LinkError(self.error)

    def close(self):
        self._fail("closed")
