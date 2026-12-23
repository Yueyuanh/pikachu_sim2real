"""HTTP Server for the Standalone Visual PACE Web Workbench (Default Port 8088)."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import threading
from typing import Any
from urllib.parse import parse_qs, urlparse

from .workbench import PaceWebWorkbench

STATIC_DIR = Path(__file__).resolve().parent / "static"


class _ReusableServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class PaceWebServer:
    """Standalone HTTP server serving static assets and JSON REST API for PACE."""

    def __init__(
        self,
        workbench: PaceWebWorkbench,
        *,
        host: str = "0.0.0.0",
        port: int = 8088,
    ) -> None:
        self.workbench = workbench
        self.host = host
        self.requested_port = int(port)
        self.port = int(port)
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> int:
        if self._server is not None:
            return self.port
        wb = self.workbench

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def _send_bytes(self, code: int, body: bytes, content_type: str) -> None:
                try:
                    self.send_response(code)
                    self.send_header("Content-Type", content_type)
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    return

            def _send_json(self, code: int, payload: dict[str, Any]) -> None:
                body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self._send_bytes(code, body, "application/json; charset=utf-8")

            def _read_json(self) -> dict[str, Any]:
                n = int(self.headers.get("Content-Length", "0") or 0)
                if n <= 0:
                    return {}
                raw = self.rfile.read(n)
                return json.loads(raw.decode("utf-8")) if raw else {}

            def do_GET(self) -> None:  # noqa: N802
                parsed = urlparse(self.path)
                path = parsed.path
                qs = parse_qs(parsed.query)
                try:
                    if path == "/api/state":
                        self._send_json(200, wb.get_state())
                        return
                    if path == "/api/health":
                        self._send_json(200, {"ok": True, "mode": wb.mode, "port": self.server.server_address[1]})
                        return
                    if path == "/api/dataset_preview":
                        dpath = (qs.get("path") or [""])[0]
                        self._send_json(200, wb.get_dataset_preview(dpath))
                        return
                    if path == "/api/fit_preview":
                        rpath = (qs.get("path") or [""])[0]
                        held = (qs.get("held_out") or ["0"])[0] in ("1", "true", "True")
                        index = int(qs["validation_index"][0]) if "validation_index" in qs else None
                        self._send_json(200, wb.get_fit_preview(rpath, use_held_out=held, validation_index=index))
                        return

                    # Static assets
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
                    self._send_json(400, {"ok": False, "error": str(exc)})

            def do_POST(self) -> None:  # noqa: N802
                path = urlparse(self.path).path
                try:
                    data = self._read_json()
                    if path == "/api/bam":
                        if data.get("action") in ("drive", "export", "head_lock", "clear_alarm"):
                            port = self.server.server_address[1]
                            allowed = (f"127.0.0.1:{port}", f"localhost:{port}")
                            if (self.client_address[0] != "127.0.0.1" or self.headers.get("Host") not in allowed
                                    or self.headers.get("Origin") != "http://" + self.headers["Host"]):
                                raise ValueError("实机启动、头部锁定与回灌请从本机工作台操作")
                        res = wb.bam_preview(data)
                    elif path == "/api/mode":
                        res = wb.set_mode(str(data.get("mode", "twin_remote")), data.get("twin_target"))
                    elif path == "/api/connect":
                        res = wb.check_connection()
                    elif path == "/api/sim_params":
                        res = wb.set_twin_sim_params(data)
                    elif path == "/api/calibration/sync":
                        res = wb.sync_calibration_from_twin_mapping(
                            mark_zero_verified=bool(data.get("mark_zero_verified", False))
                        )
                    elif path == "/api/safety_record":
                        res = wb.save_operator_safety_record(
                            str(data.get("operator", "")),
                            dict(data.get("checks") or {}),
                        )
                    elif path == "/api/preflight":
                        res = wb.run_geometry_preflight(data)
                    elif path == "/api/collect/start":
                        res = wb.start_collection(data)
                    elif path == "/api/fit/start":
                        res = wb.start_fit(data)
                    elif path == "/api/validate":
                        res = wb.run_validation(data)
                    elif path == "/api/export":
                        res = wb.export_results(data)
                    elif path == "/api/dataset/delete":
                        res = wb.delete_dataset(str(data.get("path", "")))
                    elif path == "/api/estop":
                        res = wb.emergency_stop()
                    else:
                        self._send_json(404, {"ok": False, "error": f"Unknown endpoint: {path}"})
                        return
                    self._send_json(200, res)
                except Exception as exc:
                    self._send_json(400, {"ok": False, "error": str(exc)})

        candidates = [0] if self.requested_port == 0 else [self.requested_port + offset for offset in range(10)]
        last_exc: Exception | None = None
        for cand in candidates:
            try:
                self._server = _ReusableServer((self.host, cand), _Handler)
                self.port = int(self._server.server_address[1])
                break
            except OSError as exc:
                last_exc = exc
        if self._server is None:
            raise RuntimeError(f"无法启动 PACE Web 平台 ({self.host}:{self.requested_port}): {last_exc}")

        self._thread = threading.Thread(target=self._server.serve_forever, name="pace-web-server", daemon=True)
        self._thread.start()
        return self.port

    def serve_forever(self) -> None:
        self.start()
        print("\n[PACE Web] Pikachu V038 Real2Sim-PACE 可视化辨识平台已启动：")
        print(f"   浏览器打开  : http://127.0.0.1:{self.port}")
        print(f"   默认联调目标: 数字孪生 Viser :8082 (支持页面内一键切换至实机 USB2CANFD_D)")
        print("   按 Ctrl+C 安全退出。\n")
        try:
            while self._thread is not None and self._thread.is_alive():
                self._thread.join(timeout=0.5)
        except KeyboardInterrupt:
            print("\n[PACE Web] 收到 Ctrl+C，正在安全中止任务并关闭服务...")
        finally:
            self.stop()

    def stop(self) -> None:
        try:
            self.workbench.emergency_stop()
        except Exception:
            pass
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
