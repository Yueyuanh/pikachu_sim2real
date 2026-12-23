"""BAM recordings, replay and independent configuration storage."""
import json
import math
import re
import threading
import uuid

import numpy as np
import yaml
from scipy.optimize import least_squares

from digital_twin.core.bam.dynamics import Axis, FILES, ROOT
from digital_twin.core.dspower import JOINTS
from digital_twin.core.bam.friction import BOUNDS, FIELDS

RUNS = ROOT / "02-real2sim-pace/datasets/runs/bam"
LOCK = threading.Lock()


def atomic(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(uuid.uuid4().hex + ".tmp")
    tmp.write_text(content)
    tmp.replace(path)


def file(key, kind="run"):
    if not re.fullmatch("[a-f0-9]{32}", key):
        raise ValueError("请选择有效录包")
    return RUNS / f"{key}.{kind}.json"


def read(key, kind="run"):
    return json.loads(file(key, kind).read_text())


def save(data):
    if data.get("state") != "done":
        return
    settings = data["settings"]
    if "validation_run" in settings:
        split = settings["duration"]
        def segment(rows, is_val):
            return [[r[0] - (split if is_val else 0.0), *r[1:]] for r in rows if (r[0] >= split) == is_val]
        parts = [(data["run"], segment(data["samples"], False), segment(data["commands"], False)),
                 (settings["validation_run"], segment(data["samples"], True), segment(data["commands"], True))]
        if any(not samples for _, samples, _ in parts):
            return
        for i, (key, samples, commands) in enumerate(parts):
            # Half-open intervals ensure the two sets never share a sample.
            part = dict(data, run=key, settings=settings.copy(), samples=samples, commands=commands)
            del part["settings"]["validation_run"]
            wave = part["settings"].pop("validation_wave")
            if i:
                part["settings"].update(wave=wave, center_deg=samples[0][2])
            save(part)
    else:
        path = file(data["run"])
        if not path.exists():
            atomic(path, json.dumps(data, allow_nan=False))


def check(run):
    rows = np.array(run["samples"])
    if run["state"] != "done" or len(rows) < 25 or not np.isfinite(rows).all():
        raise ValueError("有效样本不足 25 帧或录包不完整")
    times = rows[:, 0]
    if (np.diff(times).min() <= 0 or np.diff(times).max() > .25 or times[0] > .25
            or times[-1] < run["settings"]["duration"]-.25):
        raise ValueError("录包时间异常或反馈间隔过大")
    if np.ptp(rows[:,1]) < .5 or np.ptp(rows[:,2]) < .3:
        raise ValueError("目标或反馈变化太小")
    if run["source"] == "HARDWARE" and len(run["commands"]) != 5:
        raise ValueError("实机指令不完整")
    return rows


def replay(run, rows, model, delay_ms, **params):
    s = run["settings"]
    axis = Axis(run["inertia"], model, math.radians(s["center_deg"]), gravity=s.get("gravity", (0., 0.)), **params)
    hardware = run["source"] == "HARDWARE"
    commands = run["commands"] if hardware else rows[:, :2].tolist()
    t = 0.
    pos = goal = axis.q
    j = 0
    pred = []
    for end in rows[:,0].tolist():
        while t < end - 1e-8:
            while j < len(commands) and commands[j][0] + delay_ms/1000 <= t + 1e-8:
                start, at = pos, t
                goal = math.radians(commands[j][1])
                j += 1
            dt = min(.002, end-t)
            if hardware and j:
                pos = start+(goal-start)*min(1., (t-at)*1000/s["runtime_ms"])
            else:
                pos = goal
            axis.move(pos, dt)
            t += dt
        pred.append(math.degrees(axis.q))
    return np.array(pred)


def metrics(rows, predicted):
    error = predicted - rows[:,2]
    return dict(rmse=float(np.sqrt(np.mean(error**2))), peak=float(np.max(abs(error))),
                mae=float(np.mean(abs(error))), predicted=predicted.tolist(), count=len(rows))


SEED = dict(gain=7.5, friction_base=.04, friction_viscous=.12,
            friction_stribeck=.06, dtheta_stribeck=.24, alpha=1.5)


def _initial_for(keys):
    return [SEED.get(k, .001 if k.endswith("_quad") else .03) for k in keys]


def _clamp_open(val, lo, hi):
    return max(lo + 1e-6, min(hi - 1e-6, float(val)))


def _is_zero_gravity(run):
    g = run["settings"].get("gravity", (0., 0.))
    return abs(float(g[0])) < 1e-4 and abs(float(g[1])) < 1e-4


def _screen_delays(run, rows):
    keys = ("gain",) + FIELDS["m1"]
    limits = np.array([(.5, 40.)] + [BOUNDS[k] for k in FIELDS["m1"]]).T
    initial = _initial_for(keys)
    x_scale = limits[1] - limits[0]

    def eval_delay(ms):
        def residual(x):
            params = dict(zip(keys, x.tolist()))
            return replay(run, rows, "m1", ms, **params) - rows[:, 2]
        opt = least_squares(residual, initial, bounds=limits, diff_step=1e-4,
                            max_nfev=6, x_scale=x_scale)
        return float(np.mean(opt.fun ** 2))

    coarse = [(eval_delay(ms), ms) for ms in range(0, 101, 10)]
    coarse.sort()
    checked = {ms: score for score, ms in coarse}
    best_coarse = coarse[0][1]
    for neighbor in (best_coarse - 5, best_coarse + 5):
        if 0 <= neighbor <= 100 and neighbor not in checked:
            checked[neighbor] = eval_delay(neighbor)
    ranked = sorted(checked.items(), key=lambda item: (item[1], item[0]))
    return [ms for ms, _ in ranked[:3]]


def _embed_parent(parent_params, target_model):
    keys = ("gain",) + FIELDS[target_model]
    limits = {k: (.5, 40.) if k == "gain" else BOUNDS[k] for k in keys}
    defaults = dict(zip(keys, _initial_for(keys)))
    out = dict(defaults)
    for k in keys:
        if k in parent_params:
            out[k] = parent_params[k]
    if target_model == "m3":
        out["load_friction_base"] = 1e-3
    elif target_model == "m4":
        if "load_friction_base" not in parent_params:
            out["load_friction_base"] = 1e-3
        if "load_friction_stribeck" not in parent_params:
            out["load_friction_stribeck"] = 1e-3
    elif target_model == "m5":
        lb = parent_params.get("load_friction_base", 1e-3)
        ls = parent_params.get("load_friction_stribeck", 1e-3)
        out["load_friction_motor"] = lb
        out["load_friction_external"] = lb
        out["load_friction_motor_stribeck"] = ls
        out["load_friction_external_stribeck"] = ls
    elif target_model == "m6":
        out["load_friction_motor_quad"] = 1e-4
        out["load_friction_external_quad"] = 1e-4
    return [_clamp_open(out[k], *limits[k]) for k in keys]


def fit_one(run, rows, model, *, candidate_delays=None, warm_starts=None):
    fields = FIELDS[model]
    keys = ("gain",) + fields
    limits = np.array([(.5, 40.)] + [BOUNDS[k] for k in fields]).T
    x_scale = limits[1] - limits[0]
    # Fixed search seed independent of the simulator and any saved truth profile.
    initial = _initial_for(keys)
    start = dict(zip(keys, initial))
    if not candidate_delays:
        candidate_delays = _screen_delays(run, rows)
    delays_cold = list(candidate_delays[:3 if model == "m1" else 2])
    attempts = [(ms, initial) for ms in delays_cold]
    if warm_starts:
        for ms, x0 in warm_starts:
            attempts.append((ms, x0))

    max_nfev = max(40, 10 * len(keys))
    evaluations = 0
    best = None
    best_score = None
    for delay, x0 in attempts:
        def residual(x):
            nonlocal evaluations
            evaluations += 1
            params = dict(zip(keys, x.tolist()))
            return replay(run, rows, model, delay, **params) - rows[:, 2]
        opt = least_squares(residual, x0, bounds=limits, diff_step=1e-4,
                            ftol=1e-7, xtol=1e-7, max_nfev=max_nfev, x_scale=x_scale)
        rmse = float(np.sqrt(np.mean(opt.fun ** 2)))
        key = (not bool(opt.success), rmse)
        if best is None or key < best_score:
            best = (delay, opt, rmse)
            best_score = key

    delay, opt, _ = best
    initial_rmse = float(np.sqrt(np.mean((replay(run, rows, model, delay, **start) - rows[:, 2]) ** 2)))
    params = dict(zip(keys, opt.x.tolist()), delay_ms=int(delay))
    # Rank and sensitivity are evaluated exclusively on training data.
    jac = opt.jac * x_scale
    norms = np.linalg.norm(jac, axis=0)
    weak = [k for k, n in zip(keys, norms) if n < 1e-6]
    values = np.linalg.svd(jac, compute_uv=False)
    top_sv = float(values[0]) if len(values) else 0.0
    rank = int(np.sum(values > max(1e-6, top_sv * 1e-7)))
    return dict(parameters=params, fit=metrics(rows, opt.fun + rows[:, 2]),
                initial=start, initial_rmse=initial_rmse, evaluations=evaluations,
                weak=weak, rank=rank, converged=bool(opt.success),
                zero_gravity=_is_zero_gravity(run))


def fit(run):
    rows = check(run)
    candidate_delays = _screen_delays(run, rows)
    candidates = {}
    # Strictly nested order: m1 -> m2, m3 -> m4 -> m5 -> m6
    candidates["m1"] = fit_one(run, rows, "m1", candidate_delays=candidate_delays)

    def _warm(parent_keys, target):
        starts = []
        seen = set()
        for pk in parent_keys:
            pc = candidates[pk]
            ms = int(pc["parameters"]["delay_ms"])
            if ms in seen:
                continue
            seen.add(ms)
            starts.append((ms, _embed_parent(pc["parameters"], target)))
        return starts

    candidates["m2"] = fit_one(run, rows, "m2", candidate_delays=candidate_delays,
                               warm_starts=_warm(["m1"], "m2"))
    candidates["m3"] = fit_one(run, rows, "m3", candidate_delays=candidate_delays,
                               warm_starts=_warm(["m1"], "m3"))
    better_23 = min(("m2", "m3"), key=lambda k: candidates[k]["fit"]["rmse"])
    candidates["m4"] = fit_one(run, rows, "m4", candidate_delays=candidate_delays,
                               warm_starts=_warm([better_23], "m4"))
    candidates["m5"] = fit_one(run, rows, "m5", candidate_delays=candidate_delays,
                               warm_starts=_warm(["m4"], "m5"))
    candidates["m6"] = fit_one(run, rows, "m6", candidate_delays=candidate_delays,
                               warm_starts=_warm(["m5"], "m6"))
    return dict(train=run["run"], candidate_delays=candidate_delays,
                zero_gravity=_is_zero_gravity(run), candidates=candidates)


def compare(result, val):
    rows = check(val)
    tracking_rmse = float(np.sqrt(np.mean((rows[:, 1] - rows[:, 2]) ** 2)))
    zero_g = _is_zero_gravity(val)
    scores = {}
    for model, candidate in result["candidates"].items():
        pred = replay(val, rows, model, **candidate["parameters"])
        report = metrics(rows, pred)
        full_rank = candidate["rank"] == len(FIELDS[model]) + 1
        err_ok = max(report["rmse"], candidate["fit"]["rmse"]) <= 2.0
        report["eligible"] = bool(candidate["converged"] and full_rank and err_ok)
        init_pred = replay(val, rows, model, candidate["parameters"]["delay_ms"], **candidate["initial"])
        report["initial_rmse"] = float(np.sqrt(np.mean((init_pred - rows[:, 2]) ** 2)))
        report["initial_predicted"] = init_pred.tolist()
        if not candidate["converged"]:
            report["reason"] = "未收敛"
        elif not full_rank:
            if (zero_g or candidate.get("zero_gravity")) and model in ("m3", "m4", "m5", "m6"):
                report["reason"] = "参数不可区分（空载/零重力外载项无激励）"
            else:
                report["reason"] = "参数不可区分"
        elif not err_ok:
            report["reason"] = "误差超限 (>2.0°)"
        else:
            report["reason"] = "通过"
        scores[model] = report
    eligible = [m for m in scores if scores[m]["eligible"]]
    winner = None
    if eligible:
        best = min(scores[m]["rmse"] for m in eligible)
        similar = [m for m in eligible if scores[m]["rmse"] <= best * 1.01 + 1e-6]
        winner = min(similar, key=lambda m: (len(FIELDS[m]), scores[m]["rmse"], m))
        scores[winner]["reason"] = "推荐"
    return dict(passed=bool(winner), recommended=winner, tracking_rmse=tracking_rmse,
                zero_gravity=zero_g, scores=scores)


def _read_profiles():
    profiles = {}
    for source, path in FILES.items():
        if path.exists():
            try:
                cfg = yaml.safe_load(path.read_text()) or {}
                profiles[source] = cfg.get("joints", {})
            except Exception:
                profiles[source] = {}
        else:
            profiles[source] = {}
    return profiles


def process(data):
    action = data["action"]
    if action == "history":
        items = []
        for p in sorted(RUNS.glob("*.run.json"), key=lambda x: x.stat().st_mtime, reverse=True):
            r = json.loads(p.read_text())
            items.append(dict(run=r["run"], source=r["source"], settings=r["settings"],
                              count=len(r["samples"]), time=p.stat().st_mtime))
        recent = {}
        for p in sorted(RUNS.glob("*.comparison.json"), key=lambda x: x.stat().st_mtime, reverse=True):
            report = json.loads(p.read_text())
            if "scope" in report:
                m = report["recommended"]
                recent.setdefault(report["scope"], dict(model=m, rmse=report["scores"][m]["rmse"] if m else None))
        return dict(ok=True, items=items, recent=recent, profiles=_read_profiles())
    if action == "delete":
        key = str(data.get("run", ""))
        path = file(key)
        if not path.resolve().parent == RUNS.resolve() or not path.exists():
            raise ValueError("录包不存在或路径无效")
        path.unlink()
        return dict(ok=True, deleted=key)
    key = data["train"]
    train = read(key)
    if action == "load":
        return train
    if action == "fit":
        result = fit(train)
        token = uuid.uuid4().hex
        atomic(file(token, "fit"), json.dumps(result, allow_nan=False))
        return dict(ok=True, token=token, **result)
    result = read(data["token"], "fit")
    if result["train"] != key or "candidates" not in result:
        raise ValueError("训练包已变化，请重新拟合")
    s = train["settings"]
    val = read(data["validation"])
    v = val["settings"]
    if (key == val["run"] or train["source"] != val["source"]
            or any(s.get(k) != v.get(k) for k in ("id", "load", "scale", "anchor", "offset", "runtime_ms"))
            or (train["source"] == "SIMULATED" and any(s.get(k) != v.get(k)
                for k in ("model", "delay_ms", "use_profile", "profile_parameters")))
            or (s["wave"] == v["wave"] and s["amplitude"] == v["amplitude"]
                and (s["wave"] not in ("chirp", "sine") or s["frequency"] == v["frequency"]))):
        raise ValueError("请使用同来源、同轴、同负载、同模型、不同轨迹或幅频的独立录包")
    report = compare(result, val)
    winner = report["recommended"]
    if action == "validate":
        atomic(file(data["token"], "comparison"),
               json.dumps(dict(scope=train["source"] + str(s["id"]) + s["load"], validation=val["run"], **report),
                          allow_nan=False))
        return dict(ok=True, **report)
    prior = read(data["token"], "comparison")
    chosen = data.get("model") or winner
    chosen_score = prior.get("scores", {}).get(chosen)
    if (action != "export" or not chosen or not chosen_score or not chosen_score.get("eligible")
            or data.get("confirmed") is not True or prior["validation"] != val["run"]):
        raise ValueError("请先通过独立验证，再确认选中的合格模型")
    source = train["source"]
    path = FILES[source]
    name = JOINTS[s["id"]]["name"]
    entry = dict(model=chosen, parameters=result["candidates"][chosen]["parameters"],
                 inertia=train["inertia"], train=key, validation=val["run"],
                 rmse_deg=chosen_score["rmse"], servo_id=s["id"],
                 comparison=data["token"])
    with LOCK:
        cfg = yaml.safe_load(path.read_text()) if path.exists() else dict(source=source, joints={})
        if cfg["source"] != source:
            raise ValueError("配置来源冲突")
        cfg["joints"].setdefault(name, {})[s["load"]] = entry
        atomic(path, yaml.safe_dump(cfg, sort_keys=False))
    return dict(ok=True, path=str(path.relative_to(ROOT)), entry=entry, profiles=_read_profiles())
