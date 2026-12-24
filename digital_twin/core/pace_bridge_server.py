"""Lightweight HTTP/1.1 Keep-Alive PACE Motor Control Bridge inside Digital Twin.

Exposes the exact same real-motor MIT control contract as `DMCanFDRig` over localhost
so the standalone PACE Web Platform (`02-real2sim-pace/web/`) can drive the live 3D
Digital Twin (`:8082`) identically to the physical robot, and seamlessly switch to
real USB2CANFD_D hardware without changing a single line of experiment/fitting code.
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
import threading
import time
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
BRIDGE_DISCOVERY_PATH = REPO_ROOT / "digital_twin" / "logs" / ".twin_bridge.json"


class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class TwinPaceBridgeServer:
    """Runs the Digital Twin PACE JSON-RPC bridge in a daemon thread."""

    def __init__(
        self,
        backend: Any,
        *,
        host: str = "127.0.0.1",
        port: int = 8083,
        viser_port: int = 8082,
        on_mode_changed: Any = None,
        on_estop: Any = None,
        write_discovery: bool = True,
    ) -> None:
        self.backend = backend
        self.host = host
        self.requested_port = int(port)
        self.port = int(port)
        self.viser_port = int(viser_port)
        self._on_mode_changed = on_mode_changed
        self._on_estop = on_estop
        self._write_discovery = bool(write_discovery)
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> int:
        if self._server is not None:
            return self.port

        bridge = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def handle_one_request(self) -> None:
                # Browsers can reset an idle keep-alive while waiting for the next request.
                try:
                    super().handle_one_request()
                except (ConnectionResetError, BrokenPipeError):
                    self.close_connection = True

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                # Keep console clean during 200 Hz control loops
                return

            def _send_json(self, code: int, payload: dict[str, Any]) -> None:
                body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                self.wfile.write(body)

            def do_OPTIONS(self) -> None:  # noqa: N802
                self.send_response(204)
                self.send_header("Content-Length", "0")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.send_header("Access-Control-Allow-Headers", "Content-Type")
                self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
                self.end_headers()

            def _read_json(self) -> dict[str, Any]:
                n = int(self.headers.get("Content-Length", "0") or 0)
                if n <= 0:
                    return {}
                raw = self.rfile.read(n)
                return json.loads(raw.decode("utf-8")) if raw else {}

            def do_GET(self) -> None:  # noqa: N802
                path = self.path.split("?", 1)[0]
                try:
                    if path in ("/api/pace/status", "/health"):
                        st = bridge.backend.pace_remote_status()
                        st.update(
                            {
                                "viser_port": bridge.viser_port,
                                "bridge_port": bridge.port,
                                "bridge_host": bridge.host,
                            }
                        )
                        self._send_json(200, st)
                    elif path == "/api/deploy/status":
                        st = bridge.backend.deploy_remote_status()
                        st.update(
                            {
                                "viser_port": bridge.viser_port,
                                "bridge_port": bridge.port,
                                "bridge_host": bridge.host,
                            }
                        )
                        self._send_json(200, st)
                    else:
                        self._send_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})
                except Exception as exc:
                    self._send_json(500, {"ok": False, "error": str(exc)})

            def do_POST(self) -> None:  # noqa: N802
                path = self.path.split("?", 1)[0]
                try:
                    if getattr(bridge.backend, "deploy_only", False) and not path.startswith("/api/deploy/"):
                        self.close_connection = True
                        raise ValueError("Deploy 专用桥，禁止接管 PACE 或硬件")
                    if path.startswith("/api/deploy/") and (
                        self.headers.get("Origin") or self.headers.get_content_type() != "application/json"
                    ):
                        self.close_connection = True
                        raise ValueError("请通过 Stage 05 工作台操作")
                    data = self._read_json()
                    if path == "/api/pace/bam":
                        if data.get("action") in ("drive", "head_lock", "clear_alarm") and (
                            self.client_address[0] != "127.0.0.1" or self.headers.get("Origin")
                            or self.headers.get("Host") != f"127.0.0.1:{bridge.port}"
                        ):
                            raise ValueError("实机操作仅允许本机 PACE 服务")
                        from .bam_preview import request
                        res = request(bridge.backend, data)
                        self._send_json(200, dict(res, viser_port=bridge.viser_port))
                    elif path == "/api/pace/open":
                        res = bridge.backend.pace_remote_open(
                            joint_names=list(data.get("joint_names") or []),
                            backend=str(data.get("backend", "twin_sim")),
                            dt=float(data.get("dt", 0.005)),
                            physics_dt=float(data.get("physics_dt", 0.001)),
                            sim_params=data.get("sim_params"),
                            label=str(data.get("label", "")),
                        )
                        if bridge._on_mode_changed is not None:
                            try:
                                bridge._on_mode_changed()
                            except Exception:
                                pass
                        self._send_json(200, res)
                    elif path == "/api/pace/refresh_all":
                        res = bridge.backend.pace_remote_refresh_all(wait_ms=float(data.get("wait_ms", 0.0)))
                        self._send_json(200, res)
                    elif path == "/api/pace/switch_mit_mode":
                        res = bridge.backend.pace_remote_switch_mit_mode(data.get("joint_names"))
                        self._send_json(200, res)
                    elif path == "/api/pace/enable_joints":
                        res = bridge.backend.pace_remote_enable_joints(data.get("joint_names"))
                        self._send_json(200, res)
                    elif path == "/api/pace/send_mit_robot":
                        res = bridge.backend.pace_remote_send_mit_robot(
                            data.get("commands") or {},
                            wait_ms=float(data.get("wait_ms", 0.0)),
                        )
                        self._send_json(200, res)
                    elif path == "/api/pace/disable_all":
                        res = bridge.backend.pace_remote_disable_all(repeats=int(data.get("repeats", 3)))
                        self._send_json(200, res)
                    elif path == "/api/pace/clear_faults":
                        res = bridge.backend.pace_remote_clear_faults(data.get("joint_names"))
                        self._send_json(200, res)
                    elif path == "/api/pace/read_registers":
                        res = bridge.backend.pace_remote_read_registers(str(data["joint_name"]))
                        self._send_json(200, res)
                    elif path == "/api/pace/set_sim_params":
                        res = bridge.backend.pace_remote_set_sim_params(data.get("sim_params"))
                        self._send_json(200, res)
                    elif path == "/api/pace/estop":
                        reason = str(data.get("reason", "PACE 远程紧急急停"))
                        if bridge._on_estop is not None:
                            msg = bridge._on_estop(reason)
                        else:
                            msg = bridge.backend.trigger_estop(reason=reason)
                        self._send_json(200, {"ok": True, "message": msg})
                    elif path == "/api/pace/close":
                        res = bridge.backend.pace_remote_close()
                        self._send_json(200, res)
                    elif path == "/api/deploy/open":
                        res = bridge.backend.deploy_remote_open(
                            posture=str(data.get("posture", "biped")),
                            bundle_dir=data.get("bundle_dir"),
                            head_backlash=bool(data.get("head_backlash", True)),
                            head_backlash_deg=float(data.get("head_backlash_deg", 1.0)),
                            label=str(data.get("label", "l0_sim")),
                        )
                        if bridge._on_mode_changed is not None:
                            try:
                                bridge._on_mode_changed()
                            except Exception:
                                pass
                        self._send_json(200, res)
                    elif path == "/api/deploy/reset":
                        res = bridge.backend.deploy_remote_reset(posture=str(data.get("posture", "biped")))
                        self._send_json(200, res)
                    elif path == "/api/deploy/enable":
                        res = bridge.backend.deploy_remote_enable(data.get("joint_names"))
                        self._send_json(200, res)
                    elif path == "/api/deploy/disable_all":
                        res = bridge.backend.deploy_remote_disable_all(repeats=int(data.get("repeats", 3)))
                        self._send_json(200, res)
                    elif path == "/api/deploy/set_servo_torque":
                        res = bridge.backend.deploy_remote_set_servo_torque(
                            data.get("servo_ids"),
                            bool(data.get("enabled", False)),
                        )
                        self._send_json(200, res)
                    elif path == "/api/deploy/step":
                        res = bridge.backend.deploy_remote_step(
                            dm_commands=data.get("dm_commands"),
                            servo_targets=data.get("servo_targets"),
                            substeps=int(data.get("substeps", 1)),
                            servo_mode=data.get("servo_mode"),
                            torque_scale=float(data.get("torque_scale", 1.0)),
                        )
                        self._send_json(200, res)
                    elif path == "/api/deploy/mirror_push":
                        res = bridge.backend.deploy_remote_mirror_push(data)
                        if bridge._on_mode_changed is not None:
                            try:
                                bridge._on_mode_changed()
                            except Exception:
                                pass
                        self._send_json(200, res)
                    elif path == "/api/deploy/read_registers":
                        res = bridge.backend.deploy_remote_read_registers(str(data["joint_name"]))
                        self._send_json(200, res)
                    elif path == "/api/deploy/estop":
                        reason = str(data.get("reason", "Real-Deploy 远程紧急急停"))
                        if bridge._on_estop is not None:
                            msg = bridge._on_estop(reason)
                        else:
                            msg = bridge.backend.trigger_estop(reason=reason)
                        self._send_json(200, {"ok": True, "message": msg})
                    elif path == "/api/deploy/close":
                        res = bridge.backend.deploy_remote_close()
                        self._send_json(200, res)
                    else:
                        self._send_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})
                except Exception as exc:
                    self._send_json(400, {"ok": False, "error": str(exc)})

        bind_port = self.requested_port
        last_exc: Exception | None = None
        candidates = [0] if bind_port == 0 else [bind_port + offset for offset in range(10)]
        if getattr(self.backend, "deploy_only", False):
            candidates = [bind_port]
        for cand in candidates:
            try:
                srv = _ReusableThreadingHTTPServer((self.host, cand), _Handler)
                srv.socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self._server = srv
                self.port = int(srv.server_address[1])
                break
            except OSError as exc:
                last_exc = exc
        if self._server is None:
            raise RuntimeError(f"无法绑定 Digital Twin PACE Bridge 端口 ({self.host}:{self.requested_port}): {last_exc}")

        self._thread = threading.Thread(target=self._server.serve_forever, name="twin-pace-bridge", daemon=True)
        self._thread.start()

        if self._write_discovery:
            try:
                BRIDGE_DISCOVERY_PATH.parent.mkdir(parents=True, exist_ok=True)
                BRIDGE_DISCOVERY_PATH.write_text(
                    json.dumps(
                        {
                            "host": self.host,
                            "viser_port": self.viser_port,
                            "bridge_port": self.port,
                            "pid": os.getpid(),
                            "updated_at": time.time(),
                        },
                        indent=2,
                    ),
                    encoding="utf-8",
                )
            except Exception:
                pass
        return self.port

    def stop(self) -> None:
        if self._server is not None:
            try:
                self._server.shutdown()
                self._server.server_close()
            except Exception:
                pass
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        if self._write_discovery:
            try:
                if BRIDGE_DISCOVERY_PATH.is_file():
                    meta = json.loads(BRIDGE_DISCOVERY_PATH.read_text(encoding="utf-8"))
                    if int(meta.get("pid", -1)) == os.getpid():
                        BRIDGE_DISCOVERY_PATH.unlink(missing_ok=True)
            except Exception:
                pass
