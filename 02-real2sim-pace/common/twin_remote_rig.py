"""Remote Digital Twin client implementing the exact `BaseRigInterface` as real hardware.

Allows `02-real2sim-pace` (and its Web Platform) to communicate over localhost with the
running Pikachu Digital Twin (`:8082` Viser + companion PACE Bridge `:8083`) using the
100% identical motor control contract as `DMCanFDRig` (`open / refresh_all / switch_mit_mode
/ enable_joints / send_mit_robot / disable_all / clear_faults / read_registers / close`).
"""

from __future__ import annotations

import http.client
import json
from pathlib import Path
import time
from typing import Any, Mapping, Sequence
from urllib.parse import urlparse

from .config import JointRecord, REPO_ROOT
from .hardware_io import BaseRigInterface
from .safety_guard import MotorFeedback

BRIDGE_DISCOVERY_PATH = REPO_ROOT / "digital_twin" / "logs" / ".twin_bridge.json"


def resolve_twin_bridge_endpoint(
    twin_target: str | int = 8082,
    *,
    host: str = "127.0.0.1",
) -> tuple[str, int, int]:
    """Resolve `(bridge_host, bridge_port, viser_port)` from a Viser port (e.g. 8082) or bridge URL.

    Probe order:
      1. If `twin_target` is already a live `/api/pace/status` endpoint, use it directly.
      2. If `digital_twin/logs/.twin_bridge.json` matches the requested Viser port (or any live bridge),
         probe its recorded `bridge_port`.
      3. Fallback to `viser_port + 1` (e.g., 8082 -> 8083).
    """
    t_str = str(twin_target).strip()
    parsed_host = host
    port_num = 8082
    if "://" in t_str:
        u = urlparse(t_str)
        parsed_host = u.hostname or host
        port_num = int(u.port or 8082)
    elif ":" in t_str:
        h_part, p_part = t_str.rsplit(":", 1)
        parsed_host = h_part or host
        port_num = int(p_part)
    else:
        port_num = int(t_str)

    # 1. Check if caller already passed the bridge port directly
    if _probe_bridge_status(parsed_host, port_num) is not None:
        st = _probe_bridge_status(parsed_host, port_num) or {}
        return parsed_host, port_num, int(st.get("viser_port", port_num - 1))

    # 2. Check discovery file written by Digital Twin
    if BRIDGE_DISCOVERY_PATH.is_file():
        try:
            meta = json.loads(BRIDGE_DISCOVERY_PATH.read_text(encoding="utf-8"))
            b_host = str(meta.get("host", parsed_host))
            b_port = int(meta.get("bridge_port", port_num + 1))
            v_port = int(meta.get("viser_port", port_num))
            if v_port == port_num and _probe_bridge_status(b_host, b_port) is not None:
                return b_host, b_port, v_port
        except Exception:
            pass

    # 3. Standard convention: Viser 8082 -> PACE Bridge 8083
    cand_port = port_num + 1
    if _probe_bridge_status(parsed_host, cand_port) is not None:
        return parsed_host, cand_port, port_num

    # Fallback: check discovery file for any active bridge even if Viser port shifted
    if BRIDGE_DISCOVERY_PATH.is_file():
        try:
            meta = json.loads(BRIDGE_DISCOVERY_PATH.read_text(encoding="utf-8"))
            b_host = str(meta.get("host", parsed_host))
            b_port = int(meta.get("bridge_port", cand_port))
            v_port = int(meta.get("viser_port", port_num))
            if _probe_bridge_status(b_host, b_port) is not None:
                return b_host, b_port, v_port
        except Exception:
            pass

    return parsed_host, cand_port, port_num


def _probe_bridge_status(host: str, port: int, timeout: float = 0.6) -> dict[str, Any] | None:
    conn = None
    try:
        conn = http.client.HTTPConnection(host, int(port), timeout=timeout)
        conn.request("GET", "/api/pace/status")
        resp = conn.getresponse()
        body = resp.read()
        if resp.status == 200:
            doc = json.loads(body.decode("utf-8"))
            if isinstance(doc, dict) and doc.get("ok") is True and "bridge_port" in doc:
                return doc
    except Exception:
        return None
    finally:
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass
    return None


def query_twin_bridge_status(twin_target: str | int = 8082, *, host: str = "127.0.0.1") -> dict[str, Any]:
    """Query live Digital Twin PACE bridge status for the Web UI."""
    b_host, b_port, v_port = resolve_twin_bridge_endpoint(twin_target, host=host)
    st = _probe_bridge_status(b_host, b_port, timeout=1.0)
    if st is None:
        return {
            "ok": False,
            "connected": False,
            "viser_port": v_port,
            "bridge_host": b_host,
            "bridge_port": b_port,
            "error": (
                f"未检测到运行中的数字孪生 PACE 接口桥（已尝试 {b_host}:{b_port}，对应 Viser 端口 {v_port}）。"
                f"请先启动数字孪生：python3 digital_twin/launch.py --port {v_port}"
            ),
        }
    return {"connected": True, **st}


def post_twin_bridge(
    endpoint: str,
    payload: dict[str, Any] | None = None,
    *,
    twin_target: str | int = 8082,
    host: str = "127.0.0.1",
    timeout: float = 5.0,
) -> dict[str, Any]:
    b_host, b_port, _ = resolve_twin_bridge_endpoint(twin_target, host=host)
    conn = http.client.HTTPConnection(b_host, int(b_port), timeout=timeout)
    try:
        body = json.dumps(payload or {}, ensure_ascii=False).encode("utf-8")
        conn.request("POST", endpoint, body=body, headers={"Content-Type": "application/json"})
        resp = conn.getresponse()
        raw = resp.read().decode("utf-8")
        doc = json.loads(raw) if raw else {}
        if resp.status >= 400 or doc.get("ok") is False:
            raise RuntimeError(doc.get("error") or f"Twin bridge HTTP {resp.status}")
        return doc
    finally:
        conn.close()


class TwinRemotePaceRig(BaseRigInterface):
    """Live HTTP/1.1 Keep-Alive client to Digital Twin's PACE motor control bridge.

    Implements the EXACT same `BaseRigInterface` methods and `before_step` timing semantics
    as real hardware (`DMCanFDRig`), while animating the live 3D Viser scene on `:8082`.
    """

    backend_name = "mujoco_twin_remote"

    def __init__(
        self,
        joints: Sequence[JointRecord],
        *,
        twin_target: str | int = 8082,
        host: str = "127.0.0.1",
        remote_backend: str = "twin_sim",
        dt: float = 0.005,
        physics_dt: float = 0.001,
        sim_params: dict[str, Any] | None = None,
        real_time: bool = True,
        label: str = "",
        timeout: float = 5.0,
    ) -> None:
        super().__init__(joints)
        self.twin_target = twin_target
        self.host = host
        self.remote_backend = str(remote_backend or "twin_sim")
        self.backend_name = "hardware" if self.remote_backend == "hardware" else "mujoco_twin_remote"
        self.dt = float(dt)
        self.physics_dt = float(physics_dt)
        self.sim_params = dict(sim_params) if sim_params is not None else None
        self.real_time = bool(real_time) and (self.remote_backend != "hardware")
        self.label = label
        self.timeout = float(timeout)
        self._bridge_host: str = host
        self._bridge_port: int = 8083
        self._viser_port: int = 8082
        self._conn: http.client.HTTPConnection | None = None
        self._next_step_wall: float = 0.0

    def _ensure_conn(self) -> http.client.HTTPConnection:
        if self._conn is None:
            self._conn = http.client.HTTPConnection(self._bridge_host, self._bridge_port, timeout=self.timeout)
        return self._conn

    def _rpc(self, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        body = json.dumps(payload or {}, ensure_ascii=False).encode("utf-8")
        headers = {"Content-Type": "application/json", "Connection": "keep-alive"}
        for attempt in range(2):
            conn = self._ensure_conn()
            try:
                conn.request("POST", path, body=body, headers=headers)
                resp = conn.getresponse()
                raw = resp.read().decode("utf-8")
                doc = json.loads(raw) if raw else {}
                if resp.status >= 400 or doc.get("ok") is False:
                    raise RuntimeError(doc.get("error") or f"Twin bridge {path} HTTP {resp.status}")
                return doc
            except (http.client.HTTPException, ConnectionError, BrokenPipeError, OSError):
                try:
                    conn.close()
                except Exception:
                    pass
                self._conn = None
                if attempt == 1:
                    raise
        raise RuntimeError(f"Twin bridge RPC failed: {path}")

    @staticmethod
    def _parse_feedback(raw_map: Mapping[str, Mapping[str, Any]]) -> dict[str, MotorFeedback]:
        out: dict[str, MotorFeedback] = {}
        for name, d in raw_map.items():
            out[name] = MotorFeedback(
                joint_name=str(d["joint_name"]),
                q_motor=float(d["q_motor"]),
                dq_motor=float(d["dq_motor"]),
                tau_motor=float(d["tau_motor"]),
                q_robot=float(d["q_robot"]),
                dq_robot=float(d["dq_robot"]),
                tau_robot=float(d["tau_robot"]),
                err=int(d["err"]),
                t_mos=float(d["t_mos"]),
                t_rotor=float(d["t_rotor"]),
                age_ms=float(d["age_ms"]),
                fresh=bool(d["fresh"]),
            )
        return out

    def open(self) -> None:
        self._bridge_host, self._bridge_port, self._viser_port = resolve_twin_bridge_endpoint(
            self.twin_target,
            host=self.host,
        )
        if _probe_bridge_status(self._bridge_host, self._bridge_port, timeout=1.0) is None:
            raise RuntimeError(
                f"无法连接数字孪生 PACE 控制桥 ({self._bridge_host}:{self._bridge_port}，"
                f"对应 Viser 端口 {self._viser_port})，请先启动数字孪生！"
            )
        self._rpc(
            "/api/pace/open",
            {
                "joint_names": [j.name for j in self.joints],
                "backend": self.remote_backend,
                "dt": self.dt,
                "physics_dt": self.physics_dt,
                "sim_params": self.sim_params,
                "label": self.label,
            },
        )
        self._is_open = True
        self._next_step_wall = time.monotonic()

    def close(self) -> None:
        if self._is_open:
            try:
                self._rpc("/api/pace/close", {})
            except Exception:
                pass
        self._is_open = False
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None

    def refresh_all(self, wait_ms: float = 0.0) -> dict[str, MotorFeedback]:
        res = self._rpc("/api/pace/refresh_all", {"wait_ms": float(wait_ms)})
        return self._parse_feedback(res["feedback"])

    def switch_mit_mode(self, joint_names: Sequence[str] | None = None) -> dict[str, bool]:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        res = self._rpc("/api/pace/switch_mit_mode", {"joint_names": names})
        return {str(k): bool(v) for k, v in res["switched"].items()}

    def enable_joints(self, joint_names: Sequence[str] | None = None) -> None:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        self._rpc("/api/pace/enable_joints", {"joint_names": names})
        self._next_step_wall = time.monotonic()

    def disable_all(self, repeats: int = 3) -> dict[str, MotorFeedback]:
        res = self._rpc("/api/pace/disable_all", {"repeats": int(repeats)})
        return self._parse_feedback(res.get("feedback") or {})

    def clear_faults(self, joint_names: Sequence[str] | None = None) -> None:
        names = list(joint_names) if joint_names is not None else [j.name for j in self.joints]
        self._rpc("/api/pace/clear_faults", {"joint_names": names})

    def set_zero_position(self, joint_name: str) -> None:
        raise RuntimeError("数字孪生远程辨识接口不写入实机标定零点")

    def read_registers(self, joint_name: str) -> dict[str, float | int | None]:
        res = self._rpc("/api/pace/read_registers", {"joint_name": str(joint_name)})
        return dict(res["registers"])

    def send_mit_robot(
        self,
        commands: Mapping[str, tuple[float, float, float, float, float]],
        *,
        wait_ms: float = 0.0,
    ) -> dict[str, MotorFeedback]:
        self.validate_commands(commands)
        payload = {
            "commands": {
                name: [float(v[0]), float(v[1]), float(v[2]), float(v[3]), float(v[4])]
                for name, v in commands.items()
            },
            "wait_ms": float(wait_ms),
        }
        res = self._rpc("/api/pace/send_mit_robot", payload)
        if self.real_time:
            self._next_step_wall += self.dt
            rem = self._next_step_wall - time.monotonic()
            if rem > 0.0005:
                time.sleep(rem)
            elif rem < -0.05:
                self._next_step_wall = time.monotonic()
        return self._parse_feedback(res["feedback"])
