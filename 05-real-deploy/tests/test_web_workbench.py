"""HTTP integration tests for the `real-deploy` visual web workbench (L0 -> L4)."""

from __future__ import annotations

import http.client
import json
import time
from pathlib import Path
import sys

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from runtime.config import load_deploy_config
from web.server import RealDeployWebServer
from web.workbench import RealDeployWorkbench


def _http(port: int, method: str, path: str, body: dict | None = None) -> tuple[int, dict]:
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=20.0)
    try:
        raw = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Content-Type": "application/json"} if raw is not None else {}
        conn.request(method, path, body=raw, headers=headers)
        resp = conn.getresponse()
        data = json.loads(resp.read().decode("utf-8"))
        return resp.status, data
    finally:
        conn.close()


def test_web_workbench_l0_to_l4_flows(tmp_path):
    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path
    wb = RealDeployWorkbench(
        cfg,
        enable_gamepad=False,
        install_process_hooks=False,
        run_initial_l0=True,
    )
    srv = RealDeployWebServer(wb, port=0)
    port = srv.start()
    try:
        # Static index served
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=3.0)
        conn.request("GET", "/")
        resp = conn.getresponse()
        html = resp.read().decode("utf-8")
        conn.close()
        assert resp.status == 200 and "Real-Deploy" in html

        # Real V038 XML MuJoCo 3D render endpoints return valid JPEGs
        for rpath in (
            "/api/render/imu?mode=target&step=pitch_pos",
            "/api/render/imu?mode=live",
            "/api/render/joint?name=left_knee&pose=pos",
            "/api/render/pose?name=biped",
            "/api/render/pose?name=crawl_clamped",
        ):
            conn = http.client.HTTPConnection("127.0.0.1", port, timeout=20.0)
            conn.request("GET", rpath)
            r = conn.getresponse()
            img_bytes = r.read()
            conn.close()
            assert r.status == 200, f"{rpath} returned {r.status}"
            assert img_bytes[:3] == b"\xff\xd8\xff" and len(img_bytes) > 4000, f"Invalid JPEG from {rpath}"

        code, rehearsal = _http(port, "POST", "/api/l0/rehearsal", {})
        assert code == 200 and rehearsal["passed"], rehearsal
        assert rehearsal["static_err_deg"] <= 5

        # Connect local sim backend
        code, res = _http(port, "POST", "/api/connect", {"target": "sim", "servo_mode": "hold_zero"})
        assert code == 200 and res["ok"] is True

        code, shadow = _http(port, "POST", "/api/runtime/action", {"action": "shadow_eval", "duration_s": .3})
        assert code == 200 and shadow["shadow_eval"]["valid_frames"] == 15, shadow
        code, state = _http(port, "GET", "/api/state")
        assert state["shadow_eval"]["safety_trips"] == 0
        assert state["telemetry"]["fsm"]["state"] == "IDLE"
        # Device status is populated by connect, with no manual scan.
        code, state = _http(port, "GET", "/api/state")
        l1 = state["l1"]
        assert code == 200 and l1["dm_online"] == 20 and l1["servo_online"] == 3
        code, sz = _http(port, "POST", "/api/l1/servo_zero", {})
        assert code == 200 and sz["servo_mode"] == "hold_zero"
        assert l1["imu"]["ok"] and l1["dm_ok"] and l1["servo_ok"]
        code, _ = _http(port, "POST", "/api/l1/imu_align", {"action": "confirm", "aligned": True})
        assert code == 400
        for i in range(3):
            if i:
                time.sleep(0.33)
            code, doc = _http(port, "POST", "/api/l1/imu_align", {"action": "observe", "step_id":"level"})
            assert code == 200, doc
        assert doc["imu_align"]["current_step"]["id"] == "pitch_pos"
        code, _ = _http(port, "POST", "/api/stamp/generate", {"l3_passed": True})
        assert code == 400

        # L2 joint alignment + BUG-077 servo scale calc
        code, _ = _http(port, "POST", "/api/stage", {"stage": "L2"})
        assert code == 200
        code, _ = _http(port, "POST", "/api/l2/action", {"action": "baseline", "joint": "left_hip_pitch"})
        assert code == 200
        code, _ = _http(port, "POST", "/api/l2/action", {"action": "servo_scale_point", "joint": "head_yaw", "known_angle_deg": 0, "ticks": 2048})
        assert code == 200
        code, sc = _http(port, "POST", "/api/l2/action", {"action": "servo_scale_point", "joint": "head_yaw", "known_angle_deg": 30, "ticks": 2503})
        assert code == 200
        assert "270" in sc["detail"]["record"]["servo_scale"]["best_match"]

        # L3 static biped / crawl pose
        code, _ = _http(port, "POST", "/api/stage", {"stage": "L3"})
        assert code == 200
        code, st_up = _http(port, "POST", "/api/runtime/action", {"action": "stand_up", "pose_name": "crawl", "duration_s": 1.0})
        assert code == 200 and st_up["pose_name"] == "crawl" and len(st_up["overflows"]) == 0

        # E-STOP from anywhere
        code, estop = _http(port, "POST", "/api/estop", {"reason": "web test"})
        assert code == 200 and estop["ok"] is True

        # State snapshot healthy
        code, state = _http(port, "GET", "/api/state")
        assert code == 200
        assert state["imu_align"]["all_confirmed"] is False
        assert state["imu_align"]["results"]["level"]["confirmed"] is True
        assert state["telemetry"]["fsm"]["state"] == "E_STOP"
    finally:
        srv.stop()


def test_reset_during_keep_alive_and_local_target_selection(monkeypatch):
    import socket
    import struct
    import threading
    import launch_web

    # Exercise launch arguments without connecting to any devices.
    servers = []
    monkeypatch.setattr(RealDeployWebServer, "serve_forever", lambda srv: servers.append(srv))
    for args, enabled, selected in [
        ([], True, False), (["--offline"], False, False),
        (["--allow-real"], True, True), (["--root"], True, True),
        (["--host", "0.0.0.0"], False, False),
    ]:
        launch_web.main(["--no-gamepad", "--port", "0", *args])
        wb = servers[-1].workbench
        assert wb.allow_real == enabled and wb.preselect_real == selected
        assert wb.runtime is None
    srv = servers[0]
    port = srv.start()
    errors = []
    finished = threading.Event()
    original = srv._server.shutdown_request

    def shutdown(sock):
        original(sock)
        finished.set()

    monkeypatch.setattr(srv._server, "handle_error", lambda *args: errors.append(args))
    monkeypatch.setattr(srv._server, "shutdown_request", shutdown)
    try:
        with socket.create_connection(("127.0.0.1", port), timeout=3) as sock:
            sock.sendall(f"GET /api/health HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n\r\n".encode())
            resp = http.client.HTTPResponse(sock)
            resp.begin()
            assert json.loads(resp.read())["ok"]
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
        assert finished.wait(2) and not errors
        code, state = _http(port, "GET", "/api/state")
        assert code == 200 and state["allow_real"] and not state["connected"]
        # Without L0 the local selector can show hardware, but the server must reject a connection.
        import pytest
        monkeypatch.setattr("web.workbench.DeployRuntime", lambda *a, **kw: pytest.fail("L0 bypass"))
        with pytest.raises(RuntimeError, match="L0"):
            srv.workbench.connect_runtime(target="real")
    finally:
        srv.stop()


def test_twin_status_probe(tmp_path):
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
    import socket
    import threading

    cfg = load_deploy_config()
    cfg.recordings_dir = tmp_path

    fake_port_box = [0]

    class _FakeBridgeHandler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):  # noqa: A002
            pass

        def do_GET(self):  # noqa: N802
            if self.path == "/api/deploy/status":
                body = json.dumps({
                    "ok": True,
                    "mode": "deploy",
                    "mode_label": "x",
                    "deploy_sim_open": False,
                    "mirror_active": False,
                    "label": "idle",
                    "estop_active": False,
                    "viser_port": fake_port_box[0],
                    "bridge_port": fake_port_box[0],
                }).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.end_headers()

    fake_srv = ThreadingHTTPServer(("127.0.0.1", 0), _FakeBridgeHandler)
    fake_port = fake_srv.server_address[1]
    fake_port_box[0] = fake_port
    t = threading.Thread(target=fake_srv.serve_forever, daemon=True)
    t.start()
    try:
        wb = RealDeployWorkbench(
            cfg,
            twin_port=fake_port,
            enable_gamepad=False,
            install_process_hooks=False,
            run_initial_l0=False,
        )
        deadline = time.monotonic() + 3.0
        twin = {}
        while time.monotonic() < deadline:
            twin = wb.get_state()["twin"]
            if twin.get("reachable") is True:
                break
            time.sleep(0.05)
        assert twin.get("reachable") is True
        assert twin.get("mode") == "deploy"
    finally:
        fake_srv.shutdown()
        fake_srv.server_close()

    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        free_port = s.getsockname()[1]

    wb_off = RealDeployWorkbench(
        cfg,
        twin_port=free_port,
        enable_gamepad=False,
        install_process_hooks=False,
        run_initial_l0=False,
    )
    deadline = time.monotonic() + 5.0
    twin_off = {}
    while time.monotonic() < deadline:
        twin_off = wb_off.get_state()["twin"]
        if twin_off.get("reachable") is False:
            break
        time.sleep(0.05)
    assert twin_off.get("reachable") is False
