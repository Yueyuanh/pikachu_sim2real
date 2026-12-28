"""Non-blocking high-frequency blackbox recorder saving full-rate `.npz` + `.json` sidecars."""

from __future__ import annotations

from collections import deque
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import threading
import time
import traceback
from typing import Any

import numpy as np


class BlackboxRecorder:
    """Bounded queue, 0.5 s durable checkpoints, asynchronous stop and recoverable failures."""

    def __init__(
        self,
        recordings_dir: Path,
        *,
        joint_names: tuple[str, ...],
        max_frames: int = 60000,
    ) -> None:
        self.recordings_dir = Path(recordings_dir)
        self.joint_names = tuple(joint_names)
        self.max_frames = int(max_frames)
        self._lock = threading.Lock()
        self._recording = False
        self._starting = False
        self._stop_requested = False
        self._started_wall = 0.0
        self._started_iso = ""
        self._tag = "run"
        self._target = "twin"
        self._mode = "biped-only"
        self._servo_mode = "hold_zero"
        self._frames: deque[dict[str, Any]] = deque()
        self._wake = threading.Event()
        self._done = threading.Event()
        self._writer: threading.Thread | None = None
        self._error = ""
        self._flush_reason = "manual_stop"
        self._parts: list[Path] = []
        self._session_dir: Path | None = None
        self._last_persist = 0.0
        self._frame_count = 0
        self._recent_events: deque[str] = deque(maxlen=200)
        self._session_events: deque[str] = deque()
        self._global_events: deque[str] = deque(maxlen=2000)
        self._log_io_lock = threading.Lock()
        self.last_saved_path: Path | None = None
        self.last_saved_summary: dict[str, Any] | None = None

    def log_event(
        self,
        level: str,
        source: str,
        message: str,
        *,
        exc: BaseException | None = None,
        extra: dict[str, Any] | None = None,
    ) -> None:
        """Non-blocking structured software/error log entry (safe to call from RT/watchdog threads)."""
        ts = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        line = f"[{ts}] [{level.upper():<5}] [{source}] {message}"
        if extra:
            try:
                line += " | " + json.dumps(extra, ensure_ascii=False, default=str)
            except Exception:
                pass
        if exc is not None:
            tb = "".join(traceback.format_exception(type(exc), exc, exc.__traceback__)).rstrip()
            if tb:
                line += "\n" + tb
        with self._lock:
            self._recent_events.append(line)
            self._global_events.append(line)
            if self._recording or self._session_dir is not None:
                self._session_events.append(line)

    def _flush_logs(self) -> None:
        with self._lock:
            sess_lines = list(self._session_events)
            self._session_events.clear()
            glob_lines = list(self._global_events)
            self._global_events.clear()
            sdir = self._session_dir
        if not sess_lines and not glob_lines:
            return
        with self._log_io_lock:
            if sess_lines and sdir is not None and sdir.is_dir():
                try:
                    with (sdir / "events.log").open("a", encoding="utf-8") as f:
                        f.write("\n".join(sess_lines) + "\n")
                        f.flush()
                        os.fsync(f.fileno())
                except Exception:
                    pass
            if glob_lines:
                try:
                    self.recordings_dir.mkdir(parents=True, exist_ok=True)
                    with (self.recordings_dir / "deploy_software.log").open("a", encoding="utf-8") as f:
                        f.write("\n".join(glob_lines) + "\n")
                        f.flush()
                except Exception:
                    pass

    def flush_software_log_async(self) -> None:
        """Flush buffered software/error logs to disk off the caller thread."""
        threading.Thread(target=self._flush_logs, name="deploy-log-flush", daemon=True).start()

    @property
    def is_recording(self) -> bool:
        with self._lock:
            return self._recording

    @property
    def is_saving(self) -> bool:
        with self._lock:
            return bool(self._writer and self._writer.is_alive() and not self._recording)

    @property
    def healthy(self) -> bool:
        with self._lock:
            return (self._recording and not self._error
                    and (not self._frames or time.monotonic() - self._last_persist < 2.0))

    def start(self, *, target="twin", mode="biped-only", servo_mode="hold_zero", tag="run") -> str:
        with self._lock:
            if self._starting or self._recording or (self._writer and self._writer.is_alive()) or self._frames or (self._error and self._parts):
                raise RuntimeError("正在记录/保存，或有未保存数据，请先重试保存")
            self._starting = True
            self._stop_requested = False
        try:
            safe_tag = "".join(c if c.isalnum() or c in "-_" else "_" for c in tag)[:32] or "run"
            self.recordings_dir.mkdir(parents=True, exist_ok=True)
            stem = datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + safe_tag
            session_dir = self.recordings_dir / stem
            session_dir.mkdir()
            # Disk IO never holds the lock used by control/watchdog callbacks.
            with (session_dir / "session.json").open("x", encoding="utf-8") as f:
                json.dump(dict(target=target, mode=mode, servo_mode=servo_mode,
                               joint_names=self.joint_names), f)
                f.flush()
                os.fsync(f.fileno())
            with self._lock:
                if self._stop_requested:
                    raise RuntimeError("保护已取消本次日志启动")
                self._session_dir = session_dir
                self._parts = []
                self._frame_count = 0
                self._error = ""
                self._flush_reason = "manual_stop"
                self.last_saved_path = None
                self.last_saved_summary = None
                self._started_wall = self._last_persist = time.monotonic()
                self._started_iso = datetime.now().isoformat(timespec="seconds")
                self._target, self._mode, self._servo_mode, self._tag = target, mode, servo_mode, safe_tag
                self._session_events.clear()
                self._session_events.append(
                    f"[{datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]}] [INFO ] [blackbox] "
                    f"session_start target={target} mode={mode} servo_mode={servo_mode} tag={safe_tag}"
                )
                for prev_line in list(self._recent_events)[-30:]:
                    self._session_events.append(f"  (pre) {prev_line}")
                self._recording = True
                self._wake.clear()
                self._done.clear()
                self._writer = threading.Thread(target=self._writer_loop, name="deploy-blackbox", daemon=True)
                self._writer.start()
                return f"{target}_{safe_tag}"
        finally:
            with self._lock:
                self._starting = False

    def record_frame(
        self,
        *,
        t_s: float,
        fsm_state: str,
        active_policy: str,
        q_policy: np.ndarray,
        dq_policy: np.ndarray,
        tau_policy: np.ndarray,
        q_target_policy: np.ndarray,
        imu_quat_wxyz: np.ndarray,
        imu_gyro_b: np.ndarray,
        imu_acc_b: np.ndarray,
        cmd_vel: np.ndarray,
        t_mos_policy: np.ndarray | None = None,
        t_rotor_policy: np.ndarray | None = None,
        err_policy: np.ndarray | None = None,
        kp_policy: np.ndarray | None = None,
        kd_policy: np.ndarray | None = None,
        tau_ff_policy: np.ndarray | None = None,
        dq_target_policy: np.ndarray | None = None,
        data_age_ms: np.ndarray | None = None,
        imu_age_ms: float = 0.0,
        servo_torque: tuple[bool, ...] = (),
        servo_ticks: tuple[int, ...] = (),
        servo_passive: bool = True,
        estop_active: bool = False,
        reason: str = "",
    ) -> None:
        with self._lock:
            if not self._recording:
                return
            if len(self._frames) >= self.max_frames:
                self._error = "日志缓冲已满，记录中断"
                self._recording = False
                self._wake.set()
                return
            self._frame_count += 1
            self._frames.append(
                {
                    "t": float(t_s),
                    "servo_torque": servo_torque,
                    "servo_ticks": servo_ticks,
                    "servo_passive": servo_passive,
                    "fsm": fsm_state,
                    "policy": active_policy,
                    "q": np.asarray(q_policy, dtype=np.float32).copy(),
                    "dq": np.asarray(dq_policy, dtype=np.float32).copy(),
                    "tau": np.asarray(tau_policy, dtype=np.float32).copy(),
                    "q_des": np.asarray(q_target_policy, dtype=np.float32).copy(),
                    "quat": np.asarray(imu_quat_wxyz, dtype=np.float32).copy(),
                    "gyro": np.asarray(imu_gyro_b, dtype=np.float32).copy(),
                    "acc": np.asarray(imu_acc_b, dtype=np.float32).copy(),
                    "cmd": np.asarray(cmd_vel, dtype=np.float32).copy(),
                    "t_mos": (
                        np.asarray(t_mos_policy, dtype=np.float32).copy()
                        if t_mos_policy is not None
                        else np.zeros(len(self.joint_names), dtype=np.float32)
                    ),
                    "t_rot": (
                        np.asarray(t_rotor_policy, dtype=np.float32).copy()
                        if t_rotor_policy is not None
                        else np.zeros(len(self.joint_names), dtype=np.float32)
                    ),
                    "err": (
                        np.asarray(err_policy, dtype=np.int32).copy()
                        if err_policy is not None
                        else np.zeros(len(self.joint_names), dtype=np.int32)
                    ),
                    "estop": int(bool(estop_active)),
                    "reason": reason,
                    "kp": np.zeros(len(self.joint_names)) if kp_policy is None else np.array(kp_policy, copy=True),
                    "kd": np.zeros(len(self.joint_names)) if kd_policy is None else np.array(kd_policy, copy=True),
                    "tau_ff": np.zeros(len(self.joint_names)) if tau_ff_policy is None else np.array(tau_ff_policy, copy=True),
                    "dq_des": np.zeros(len(self.joint_names)) if dq_target_policy is None else np.array(dq_target_policy, copy=True),
                    "data_age_ms": np.full(len(self.joint_names), np.nan) if data_age_ms is None else np.array(data_age_ms, copy=True),
                    "imu_age_ms": float(imu_age_ms),
                }
            )

    def request_flush(self, *, flush_reason="manual_stop") -> None:
        """Safety callback: only signal the existing writer; never do disk IO here."""
        with self._lock:
            first_stop = not self._stop_requested
            self._stop_requested = True
            self._recording = False
            if first_stop or flush_reason.startswith("estop:"):
                self._flush_reason = flush_reason
        self._wake.set()

    @staticmethod
    def _atomic_npz(path, arrays):
        temp = path.with_suffix(".tmp")
        with temp.open("wb") as f:
            np.savez_compressed(f, **arrays)
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp, path)
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)

    def _checkpoint(self):
        self._flush_logs()
        with self._lock:
            frames = list(self._frames)
        if not frames:
            return
        aliases = dict(quat="quat_wxyz", gyro="gyro_b", acc="acc_b", cmd="cmd_vel",
                       t_rot="t_rotor", err="err_code", fsm="fsm_state", policy="active_policy")
        arrays = {aliases.get(key, key): np.asarray([f[key] for f in frames]) for key in frames[0]}
        arrays["joint_names"] = np.asarray(self.joint_names)
        path = self._session_dir / f"part_{len(self._parts):06d}.npz"
        self._atomic_npz(path, arrays)
        with self._lock:
            self._parts.append(path)
            # Release only samples that reached a durable checkpoint.
            for _ in frames:
                self._frames.popleft()
            self._last_persist = time.monotonic()

    def _finalize(self):
        self._flush_logs()
        if not self._parts:
            return None
        chunks = []
        retained = 0
        for part in reversed(self._parts):
            with np.load(part, allow_pickle=False) as data:
                chunks.append({key: data[key] for key in data.files})
                retained += len(data["t"])
            if retained >= self.max_frames:
                break
        chunks.reverse()
        arrays = {key: (chunks[0][key] if key == "joint_names" else np.concatenate([c[key] for c in chunks])[-self.max_frames:])
                  for key in chunks[0]}
        if self._flush_reason.startswith("estop:"):
            arrays["estop"][-1] = 1
        path = self.recordings_dir / (self._session_dir.name + ".npz")
        self._atomic_npz(path, arrays)
        t = arrays["t"]
        duration = float(t[-1] - t[0]) if len(t) > 1 else 0.0
        q = arrays["quat_wxyz"]
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q[:, 1]**2 + q[:, 2]**2), -1, 1)))
        log_name = ""
        src_log = self._session_dir / "events.log"
        if src_log.is_file():
            dst_log = path.with_suffix(".log")
            try:
                shutil.copyfile(src_log, dst_log)
                log_name = dst_log.name
            except Exception:
                pass
        summary = dict(file=path.name, path=str(path), log_file=log_name, started_at=self._started_iso,
                       flush_reason=self._flush_reason, target=self._target, mode=self._mode,
                       servo_mode=self._servo_mode, num_frames=len(t), duration_s=round(duration, 3),
                       avg_hz=round((len(t)-1)/duration, 1) if duration > 0 else 0,
                       period_p99_ms=round(float(np.percentile(np.diff(t)*1000, 99)), 2) if len(t) > 1 else None,
                       max_tilt_deg=round(float(np.max(tilt)), 2),
                       max_track_err_rad=round(float(np.max(np.abs(arrays["q_des"]-arrays["q"]))), 4),
                       max_abs_tau_nm=round(float(np.max(np.abs(arrays["tau"]))), 3),
                       max_mos_temp_c=round(float(np.max(arrays["t_mos"])), 1),
                       estop_frames=int(np.sum(arrays["estop"])), size_kb=round(path.stat().st_size/1024, 1),
                       recovery_dir=str(self._session_dir), final_frame_limit=self.max_frames)
        meta = path.with_suffix(".json")
        tmp = meta.with_suffix(".tmp")
        with tmp.open("w", encoding="utf-8") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, meta)
        with self._lock:
            self.last_saved_path, self.last_saved_summary = path, summary
            self._error = ""
        return path

    def _writer_loop(self):
        try:
            while True:
                self._wake.wait(0.5)
                self._wake.clear()
                self._checkpoint()
                with self._lock:
                    stopped = not self._recording
                if stopped:
                    self._finalize()
                    return
        except Exception as exc:
            with self._lock:
                self._error = f"日志保存失败，保留缓冲和分段文件: {exc}"
                self._recording = False
        finally:
            self._done.set()

    def stop_and_flush(self, *, flush_reason="manual_stop") -> Path | None:
        self.request_flush(flush_reason=flush_reason)
        worker = self._writer
        if worker and worker.is_alive():
            if not self._done.wait(2.0):
                raise RuntimeError("日志仍在后台保存，请检查存储状态")
        with self._lock:
            retry = bool(self._error and (self._frames or self._parts))
        if retry:
            # Explicit retry, after the previous writer has finished.
            self._checkpoint()
            self._finalize()
        if self._error:
            raise RuntimeError(self._error)
        return self.last_saved_path

    def status_dict(self) -> dict[str, Any]:
        with self._lock:
            n = len(self._frames)
            dur = (time.monotonic() - self._started_wall) if self._recording else 0.0
            return {
                "recording": self._recording,
                "healthy": not self._error and (not self._frames or time.monotonic() - self._last_persist < 2.0),
                "error": self._error,
                "saving": bool(self._writer and self._writer.is_alive() and not self._recording),
                "checkpoint_count": len(self._parts),
                "recovery_dir": str(self._session_dir or ""),
                "num_frames": self._frame_count,
                "buffered_frames": n,
                "duration_s": round(dur, 2),
                "target": self._target,
                "tag": self._tag,
                "last_saved": self.last_saved_summary,
            }

    def list_recordings(self, limit: int = 20) -> list[dict[str, Any]]:
        if not self.recordings_dir.is_dir():
            return []
        rows: list[dict[str, Any]] = []
        for meta_path in sorted(self.recordings_dir.glob("*.json"), reverse=True)[:limit]:
            try:
                rows.append(json.loads(meta_path.read_text(encoding="utf-8")))
            except Exception:
                continue
        return rows
