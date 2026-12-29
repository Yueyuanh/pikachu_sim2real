"""Pure-stdlib HTTP/1.1 server for the `real-deploy` visual workbench (default :8090)."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
import math
import signal
from pathlib import Path
import threading
from typing import Any
from urllib.parse import parse_qs, urlparse

from preflight.check_hw_readonly import IMU_STEPS

from .robot_renderer import RobotXmlRenderer
from .workbench import RealDeployWorkbench

STATIC_DIR = Path(__file__).resolve().parent / "static"


def _finite_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _finite_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_json(v) for v in value]
    return value


class _ReusableServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class RealDeployWebServer:
    def __init__(
        self,
        workbench: RealDeployWorkbench,
        *,
        host: str = "127.0.0.1",
        port: int = 8090,
    ) -> None:
        if workbench.allow_real and host not in ("127.0.0.1", "localhost"):
            raise ValueError("实机工作台仅允许本机访问")
        self.workbench = workbench
        self._commands = threading.Lock()
        self._owner = None
        self._closing = False
        self.host = host
        self.requested_port = int(port)
        self.port = int(port)
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None
        self.renderer = RobotXmlRenderer(workbench.cfg)

    def start(self) -> int:
        if self._server is not None:
            return self.port
        srv = self
        wb = self.workbench
        renderer = self.renderer

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def handle_one_request(self) -> None:
                # Browsers can reset an idle keep-alive while waiting for the next request.
                try:
                    super().handle_one_request()
                except (ConnectionResetError, BrokenPipeError):
                    self.close_connection = True

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def _send_bytes(self, code: int, body: bytes, content_type: str) -> None:
                try:
                    self.send_response(code)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("X-Frame-Options", "DENY")
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    self.close_connection = True

            def _send_json(self, code: int, payload: dict[str, Any]) -> None:
                try:
                    body = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
                except ValueError:
                    body = json.dumps(_finite_json(payload), ensure_ascii=False, allow_nan=False).encode("utf-8")
                self._send_bytes(code, body, "application/json; charset=utf-8")

            def _read_json(self) -> dict[str, Any]:
                n = int(self.headers.get("Content-Length", "0") or 0)
                if not 0 < n <= 65536 or self.headers.get_content_type() != "application/json":
                    self.close_connection = True
                    raise ValueError("需要 JSON 请求")
                host = self.headers.get("Host")
                if wb.allow_real and host not in (f"127.0.0.1:{srv.port}", f"localhost:{srv.port}"):
                    raise ValueError("请在本机打开现场工作台")
                if self.headers.get("Origin") not in (None, f"http://{host}"):
                    raise ValueError("拒绝跨站控制请求")
                raw = self.rfile.read(n)
                data = json.loads(raw.decode("utf-8"))
                if not isinstance(data, dict):
                    raise ValueError("请求格式无效")
                json.dumps(data, allow_nan=False)
                return data

            def do_GET(self) -> None:  # noqa: N802
                parsed = urlparse(self.path)
                path = parsed.path
                qs = parse_qs(parsed.query)
                try:
                    if path == "/api/health":
                        self._send_json(200, {"ok": True, "service": "real-deploy", "port": self.server.server_address[1]})
                        return
                    if path == "/api/state":
                        self._send_json(200, wb.get_state())
                        return
                    if path == "/api/render/imu":
                        mode = (qs.get("mode") or ["target"])[0]
                        step_id = (qs.get("step") or [wb.imu_align.current_step()["id"]])[0]
                        step = next(s for s in IMU_STEPS if s["id"] == step_id)
                        if mode == "live":
                            rt = wb.runtime
                            snap = rt.latest_snapshot if rt else None
                            quat = wb.imu_align.relative_quat(snap.imu.quat_wxyz) if snap else [1., 0., 0., 0.]
                            jpg = renderer.render_imu_live(step_id, quat)
                        else:
                            jpg = renderer.render_imu_target(step_id, step["target_rpy_deg"])
                        self._send_bytes(200, jpg, "image/jpeg")
                        return
                    if path == "/api/render/joint":
                        jname = (qs.get("name") or [wb.joint_align.active_joint])[0]
                        pose = (qs.get("pose") or ["pos"])[0]
                        q_pol = None
                        if pose == "live" and wb.runtime is not None:
                            tel = wb.runtime.telemetry_dict()
                            if tel.get("joints"):
                                q_pol = [j["q_rad"] for j in sorted(tel["joints"], key=lambda x: x["policy_idx"])]
                        jpg = renderer.render_joint(jname, pose=pose, q_policy=q_pol)
                        self._send_bytes(200, jpg, "image/jpeg")
                        return
                    if path == "/api/render/pose":
                        pname = (qs.get("name") or ["biped"])[0]
                        q_pol, quat, bpos = None, None, None
                        if pname == "live" and wb.runtime is not None:
                            tel = wb.runtime.telemetry_dict()
                            if tel.get("joints"):
                                q_pol = [j["q_rad"] for j in sorted(tel["joints"], key=lambda x: x["policy_idx"])]
                            quat = tel["imu"]["quat_wxyz"]
                            if tel.get("base_z_m") is not None:
                                bpos = [0.0, 0.0, float(tel["base_z_m"])]
                        jpg = renderer.render_pose(pname, q_policy=q_pol, quat_wxyz=quat, base_pos_w=bpos)
                        self._send_bytes(200, jpg, "image/jpeg")
                        return

                    rel = "index.html" if path in ("/", "") else path.lstrip("/")
                    fpath = (STATIC_DIR / rel).resolve()
                    if STATIC_DIR.resolve() not in fpath.parents and fpath != STATIC_DIR.resolve():
                        self._send_json(403, {"ok": False, "error": "Forbidden"})
                        return
                    if not fpath.is_file():
                        self._send_json(404, {"ok": False, "error": f"Not found: {path}"})
                        return
                    ctype, _ = mimetypes.guess_type(str(fpath))
                    self._send_bytes(200, fpath.read_bytes(), (ctype or "application/octet-stream") + "; charset=utf-8")
                except Exception as exc:
                    if wb.runtime is not None:
                        wb.runtime.blackbox.log_event("ERROR", "web_get", f"GET {path}: {exc}", exc=exc)
                        wb.runtime.blackbox.flush_software_log_async()
                    self._send_json(500, {"ok": False, "error": str(exc)})

            def do_POST(self) -> None:  # noqa: N802
                path = urlparse(self.path).path
                try:
                    data = self._read_json()
                    if path == "/api/estop":
                        self._send_json(200, wb.emergency_stop(str(data.get("reason", "Web 紧急急停"))))
                        return
                    client = self.headers.get("X-Operator")
                    heartbeat = path == "/api/runtime/action" and data.get("action") == "heartbeat"
                    if heartbeat and srv._owner and client == srv._owner:
                        self._send_json(200, wb.runtime_action(data))
                        return
                    if not srv._commands.acquire(blocking=False):
                        raise RuntimeError("上一项操作进行中，请稍后重试")
                    try:
                        if srv._closing:
                            raise RuntimeError("工作台正在退出")
                        if srv._owner and client != srv._owner and path != "/api/disconnect":
                            raise RuntimeError("实机由另一个页面控制，请先断开")
                        self._dispatch(path, data, client)
                    finally:
                        srv._commands.release()
                except Exception as exc:
                    if wb.runtime is not None:
                        wb.runtime.blackbox.log_event("ERROR", "web_post", f"POST {path}: {exc}", exc=exc)
                        wb.runtime.blackbox.flush_software_log_async()
                    self._send_json(400, {"ok": False, "error": str(exc)})

            def _dispatch(self, path, data, client):
                if path == "/api/connect":
                    if data.get("target") == "real" and not client:
                        raise RuntimeError("实机连接请使用现场工作台")
                    res = wb.connect_runtime(
                        target=str(data.get("target", "twin")),
                        twin_port=int(data["twin_port"]) if data.get("twin_port") else None,
                        deploy_mode=str(data["deploy_mode"]) if data.get("deploy_mode") else None,
                        servo_mode=str(data["servo_mode"]) if data.get("servo_mode") else None,
                        torque_scale=float(data.get("torque_scale", 1.0)),
                        mirror_twin=bool(data.get("mirror_twin", False)),
                    )
                    if res["target"] == "real":
                        srv._owner = client
                elif path == "/api/disconnect":
                    try:
                        res = wb.disconnect_runtime()
                    finally:
                        srv._owner = None
                elif path == "/api/bundle":
                    res = wb.select_bundle(str(data.get("bundle", "")))
                elif path == "/api/stage":
                    res = wb.set_stage(str(data.get("stage", "L0")))
                elif path == "/api/clear_estop":
                    res = wb.clear_estop()
                elif path == "/api/l0/rehearsal":
                    res = wb.rehearse()
                elif path == "/api/l0/run":
                    res = wb.run_l0(run_contract_script=bool(data.get("run_contract_script", True)))
                elif path == "/api/l1/scan":
                    res = wb.run_l1_scan()
                elif path == "/api/l1/servo_zero":
                    res = wb.disable_and_zero_servos()
                elif path == "/api/l1/imu_align":
                    res = wb.imu_align_action(data)
                elif path == "/api/l2/action":
                    res = wb.l2_action(data)
                elif path == "/api/runtime/action":
                    res = wb.runtime_action(data)
                elif path == "/api/gamepad/velocity":
                    res = wb.update_gamepad_velocity(data)
                elif path == "/api/stamp/generate":
                    res = wb.generate_stamp(data)
                elif path == "/api/recording/replay_twin":
                    res = wb.replay_recording_to_twin(str(data.get("file", "")))
                else:
                    self._send_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})
                    return
                self._send_json(200, res)


        candidates = [self.requested_port]
        last_exc: Exception | None = None
        for cand in candidates:
            try:
                self._server = _ReusableServer((self.host, cand), _Handler)
                self.port = int(self._server.server_address[1])
                break
            except OSError as exc:
                last_exc = exc
        if self._server is None:
            raise RuntimeError(f"无法启动 Real-Deploy Web 服务 ({self.host}:{self.requested_port}): {last_exc}")

        self._thread = threading.Thread(target=self._server.serve_forever, name="real-deploy-web", daemon=True)
        self._thread.start()
        return self.port

    def serve_forever(self) -> None:
        self.start()
        print("\n[real-deploy] Pikachu V038 实机部署验证与控制工作台已启动：")
        print(f"   浏览器打开  : http://{self.host}:{self.port}")
        print(f"   数字孪生目标: http://127.0.0.1:{self.workbench.twin_port} (deploy 模式)")
        print("   按 Ctrl+C 安全退出（自动下发 3×0xFD + 关闭舵机扭矩）。\n")
        def exit_signal(signum, frame):
            raise KeyboardInterrupt
        for sig in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, exit_signal)
        try:
            while self._thread is not None and self._thread.is_alive():
                self._thread.join(timeout=0.5)
        except KeyboardInterrupt:
            print("\n[real-deploy] 收到退出信号，正在关闭所有电机使能...")
        finally:
            self.stop()

    def stop(self) -> None:
        self._closing = True
        try:
            try:
                if self.workbench.runtime and self.workbench.runtime.fsm.state.is_armed:
                    self.workbench.emergency_stop("工作台关闭")
            finally:
                with self._commands:
                    self.workbench.close()
        finally:
            self._close_server()

    def _close_server(self) -> None:
        self.renderer.close()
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
