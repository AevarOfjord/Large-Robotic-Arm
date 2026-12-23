import json
import threading
import time
import urllib.error
import urllib.request

import pytest

from armctl.arm import connect
from armctl.server import App, make_server


@pytest.fixture
def web(tmp_path):
    app = App(lambda: connect("sim"), tmp_path)
    app.arm.sim.speedup = 20
    server = make_server(app, 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_port}"

    def call(path, data=None, **headers):
        body = None if data is None else json.dumps(data).encode()
        h = {"Content-Type": "application/json", **headers}
        try:
            with urllib.request.urlopen(urllib.request.Request(base + path, body, h)) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.read()
    call.app = app

    def until(f):
        end = time.time() + 8
        while not f(json.loads(call("/api/state")[1])):
            assert time.time() < end
            time.sleep(0.02)
    call.until = until
    yield call
    server.shutdown()
    server.server_close()
    app.arm.link.close()
    app.arm.sim.close()


def test_home_play_and_stop(web):
    assert web("/api/home", {"rested": True})[0] == 200
    web.until(lambda s: s["status"] == "ready" and not s["activity"])
    steps = [{"kind": "move", "joints": [0, 20, 60, 40, 0]}, {"kind": "wait", "value": 60}]
    assert web("/api/play", {"steps": steps, "loops": 0, "speed": 1})[0] == 200
    web.until(lambda s: s["step"] == 1)
    assert web("/api/stop", {})[0] == 200
    web.until(lambda s: not s["activity"] and s["status"] == "ready")
    assert json.loads(web("/api/state")[1])["message"]["text"] == ""


def test_refusals_reach_the_page(web):
    web("/api/park", {})
    web.until(lambda s: "Home the arm" in s["message"]["text"])


def test_other_websites_are_refused(web):
    assert web("/api/home", {"rested": True}, Origin="http://evil.example")[0] == 403
    assert web("/api/state", Host="evil.example:80")[0] == 403
    assert web("/api/home", {"rested": True}, **{"Content-Type": "text/plain"})[0] == 415
    assert web.app.arm.activity is None


def test_programs(web):
    steps = [{"kind": "wait", "value": 1}]
    assert web("/api/save", {"name": "Pick up", "steps": steps})[0] == 200
    assert json.loads(web("/api/programs")[1]) == ["Pick up"]
    assert json.loads(web("/api/programs/Pick%20up")[1]) == steps
    assert web("/api/save", {"name": "../x", "steps": steps})[0] == 409
    assert web("/api/programs/..%2Fx")[0] == 404
    assert web("/api/delete", {"name": "Pick up"})[0] == 200
    assert json.loads(web("/api/programs")[1]) == []


@pytest.mark.parametrize("action,data", [
    ("jog_joint", {"joint": 9, "direction": 1, "speed": 1}), ("jog_line", {"axis": "q", "direction": 1, "speed": 1}),
    ("grip", {}), ("move", {"joints": [1], "speed": 1}), ("nothing", {})])
def test_bad_requests(web, action, data):
    assert web(f"/api/{action}", data)[0] in (400, 404, 409)


def test_files(web):
    assert b"<title>Arm control" in web("/")[1]
    assert web("/vendor/three.module.js")[0] == 200
    assert web("/../server.py")[0] == 404
