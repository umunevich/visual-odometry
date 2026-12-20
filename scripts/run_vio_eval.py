#!/usr/bin/env python3
"""Honest VO vs VIO comparison on EuRoC MAV (ASL format).

For each sequence the same monocular frontend (``MonoVO``) is run once; the IMU is
fused on top of it by the error-state EKF. Rows in the result table:

  vo_sim3    VO without IMU, Sim(3) alignment to ground truth  -> scale is an *oracle*
  vo_se3     VO without IMU, SE(3) alignment only               -> shows the missing scale
  vio_se3    VIO, SE(3) alignment only (no scale fitting)       -> scale must come from the IMU
  vio_se3_all  same, but on every frame VIO produced (incl. VO-lost frames)
  legacy_*   previous VO pipeline (src/vo.py), Sim(3), for continuity with earlier numbers

Ground truth is used only here, for metrics. Trajectories are compared as *camera*
trajectories: GT camera pose = GT body pose * T_BS(cam0).

Metrics (evo): ATE RMSE, RPE (translation, RMSE) for 1 m and 10 m segments,
scale error = 100 * (1/s - 1) where s is the Sim(3) scale that maps the estimate onto GT
(positive = estimate too large), drift = mean RPE(10 m) / 10 m * 100 %.
Timing excludes PNG decoding.
"""

from __future__ import annotations

import argparse
import copy
import csv
import importlib.util
import json
import os
import platform
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
VO_UAV = REPO_ROOT / "vo-uav"
sys.path.insert(0, str(VO_UAV))
os.environ.setdefault("VO_CONFIG_STORAGE", str(VO_UAV / "storage/configs"))

from evo.core import metrics, sync  # noqa: E402
from evo.core.trajectory import PoseTrajectory3D  # noqa: E402
from evo.core.units import Unit  # noqa: E402

from src.vio import so3  # noqa: E402
from src.vio.euroc import EurocSequence, load_sequence  # noqa: E402
from src.vio.frontend import FrontendConfig  # noqa: E402
from src.vio.pipeline import VioConfig, run_sequence  # noqa: E402

DEFAULT_SEQUENCES = ["MH_01_easy", "MH_02_easy", "MH_03_medium", "V1_01_easy", "V1_02_medium"]
DEV_SEQUENCES = {"V1_01_easy"}  # hyper-parameters were chosen on this sequence
LEGACY_BUGGY_REV = "b235850"    # vo-uav commit before the pose-composition fix


# ---------------------------------------------------------------------------- trajectories
def gt_camera_trajectory(seq: EurocSequence, t0_ns: int) -> PoseTrajectory3D:
    gt = seq.ground_truth()
    T_bc = seq.cam.T_BS
    poses = []
    for p, q in zip(gt.p, gt.q_wxyz):
        T = np.eye(4)
        T[:3, :3] = so3.quat_wxyz_to_R(q)
        T[:3, 3] = p
        poses.append(T @ T_bc)
    return PoseTrajectory3D(poses_se3=poses, timestamps=(gt.t_ns - t0_ns) * 1e-9)


def to_evo(t_ns, positions, rotations, t0_ns) -> PoseTrajectory3D:
    poses = []
    for p, R in zip(positions, rotations):
        T = np.eye(4)
        T[:3, :3] = so3.orthonormalize(R)
        T[:3, 3] = p
        poses.append(T)
    return PoseTrajectory3D(poses_se3=poses, timestamps=(np.asarray(t_ns, np.int64) - t0_ns) * 1e-9)


def subset(traj: PoseTrajectory3D, keep_ts: np.ndarray) -> PoseTrajectory3D:
    mask = np.isin(np.round(traj.timestamps, 6), np.round(keep_ts, 6))
    return PoseTrajectory3D(poses_se3=[traj.poses_se3[i] for i in np.nonzero(mask)[0]],
                            timestamps=traj.timestamps[mask])


def evaluate(ref: PoseTrajectory3D, est: PoseTrajectory3D, *, sim3: bool, rpe: bool = True) -> dict:
    # 3 ms for EuRoC (GT at 200 Hz); 0.6 x the GT period for slower ground truth such as the
    # 120 Hz motion capture of TUM-VI (otherwise most frames find no GT sample within 3 ms).
    max_diff = max(0.003, 0.6 * float(np.median(np.diff(ref.timestamps))))
    ref_s, est_s = sync.associate_trajectories(ref, est, max_diff=max_diff)
    # Optimal Sim(3) scale (for the scale-error column), computed on a copy.
    probe = copy.deepcopy(est_s)
    _, _, s_opt = probe.align(ref_s, correct_scale=True)
    est_a = copy.deepcopy(est_s)
    est_a.align(ref_s, correct_scale=sim3)
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref_s, est_a))
    out = {
        "n": est_s.num_poses,
        "ate_rmse_m": float(ape.get_statistic(metrics.StatisticsType.rmse)),
        "sim3_scale": float(s_opt),
        "scale_err_pct": float(100.0 * (1.0 / s_opt - 1.0)) if s_opt > 0 else float("nan"),
        "aligned": est_a,
        "ref": ref_s,
    }
    for delta in (1.0, 10.0):
        key = f"rpe{int(delta)}_m"
        out[key] = float("nan")
        out[key + "_mean"] = float("nan")
        if not rpe:
            continue
        try:
            r = metrics.RPE(metrics.PoseRelation.translation_part, delta=delta, delta_unit=Unit.meters,
                            all_pairs=True, rel_delta_tol=0.1)
            r.process_data((ref_s, est_a))
            out[key] = float(r.get_statistic(metrics.StatisticsType.rmse))
            out[key + "_mean"] = float(r.get_statistic(metrics.StatisticsType.mean))
        except Exception as exc:  # e.g. trajectory shorter than delta
            print(f"    RPE {delta} m unavailable: {exc}")
    out["drift_pct"] = out["rpe10_m_mean"] / 10.0 * 100.0
    return out


# ---------------------------------------------------------------------------- legacy VO
def load_legacy_module(rev: str | None):
    """Import src/vo.py at HEAD (rev=None) or at an older vo-uav revision."""
    if rev is None:
        from src import vo as mod
        return mod
    src = subprocess.run(["git", "-C", str(VO_UAV), "show", f"{rev}:src/vo.py"],
                         check=True, capture_output=True, text=True).stdout
    tmp = Path(tempfile.mkdtemp()) / f"vo_legacy_{rev}.py"
    tmp.write_text(src, encoding="utf-8")
    spec = importlib.util.spec_from_file_location(f"vo_legacy_{rev}", tmp)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run_legacy(seq: EurocSequence, rev: str | None, max_frames: int | None):
    from src.config_store import load_vo_profile

    mod = load_legacy_module(rev)
    vo = mod.VisualOdometry.from_profile(load_vo_profile("euroc_default"))
    n = len(seq) if max_frames is None else min(len(seq), max_frames)
    t_ns, pos = [], []
    elapsed = 0.0
    for i in range(n):
        img = seq.load_image(i)
        tic = time.perf_counter()
        p = vo.process_frame(img)
        elapsed += time.perf_counter() - tic
        t_ns.append(int(seq.cam_t_ns[i]))
        pos.append(np.asarray(p, float).ravel())
    return np.array(t_ns), np.array(pos), 1000.0 * elapsed / max(n, 1)


# ---------------------------------------------------------------------------- reporting
COLUMNS = [
    ("sequence", "Послідовність"),
    ("method", "Метод"),
    ("alignment", "Вирівнювання"),
    ("ate_rmse_m", "ATE RMSE, м"),
    ("rpe1_m", "RPE 1 м, м"),
    ("rpe10_m", "RPE 10 м, м"),
    ("scale_err_pct", "Похибка масштабу, %"),
    ("drift_pct", "Дрейф, % відстані"),
    ("coverage_pct", "Покриття кадрів, %"),
    ("fps", "Кадр/с"),
    ("ms_per_frame", "мс/кадр"),
]

METHOD_LABELS = {
    "vo_sim3": ("VO без IMU", "Sim(3) — масштаб з еталону (оракул)"),
    "vo_se3": ("VO без IMU", "SE(3), без масштабу"),
    "vio_se3": ("VIO (ESKF)", "SE(3), без масштабу"),
    "vio_se3_all": ("VIO (ESKF), усі кадри", "SE(3), без масштабу"),
    "legacy_fixed_sim3": ("Legacy VO (виправлений)", "Sim(3) — оракул"),
    "legacy_buggy_sim3": ("Legacy VO (до виправлення)", "Sim(3) — оракул"),
}


def fmt(v, nd=3):
    if v is None or (isinstance(v, float) and not np.isfinite(v)):
        return "—"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def write_tables(rows: list[dict], out_dir: Path, meta: dict) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    with (out_dir / "vio_results.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=[c for c, _ in COLUMNS] + ["n_eval", "dev_sequence", "notes"])
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in w.fieldnames})

    lines = [
        "# VO без IMU vs VIO на EuRoC MAV",
        "",
        f"Згенеровано `scripts/run_vio_eval.py` {meta['date_utc']} "
        f"(vo-uav `{meta['vo_uav_commit']}`, repo `{meta['repo_commit']}`).",
        "",
        "Траєкторії камери cam0 (еталон = поза тіла з `state_groundtruth_estimate0` × `T_BS` камери). "
        "Еталон використано **лише для метрик**; ні ініціалізація, ні фільтр його не бачать.",
        "",
        "* **Sim(3)** — масштаб підганяється до еталону (оракул; у реальному польоті недоступний).",
        "* **SE(3)** — лише поворот і зсув; масштаб має бути метричним сам по собі.",
        "* Рядки VO та VIO порівнюються на **спільних кадрах** (де VO відстежує і VIO вже "
        "ініціалізовано). «VIO, усі кадри» — всі кадри після ініціалізації VIO, включно з тими, "
        "де VO втратив трекінг.",
        "* Похибка масштабу = 100·(1/s − 1), s — оптимальний Sim(3)-масштаб оцінка→еталон "
        "(«+» — траєкторія завелика). Дрейф = середнє RPE(10 м)/10 м.",
        "* Швидкодія без декодування PNG; VIO = фронтенд VO + EKF. "
        f"Машина: {meta['machine']}.",
        f"* **{', '.join(sorted(DEV_SEQUENCES))}** — послідовність, на якій підбирались "
        "гіперпараметри (позначено †). Інші послідовності — без підлаштування.",
        "",
    ]
    header = "| " + " | ".join(h for _, h in COLUMNS) + " |"
    lines += [header, "|" + "---|" * len(COLUMNS)]
    for r in rows:
        seq = r["sequence"] + (" †" if r.get("dev_sequence") else "")
        vals = [seq] + [fmt(r.get(c), 1 if c in ("coverage_pct", "fps", "ms_per_frame", "scale_err_pct", "drift_pct") else 3)
                        for c, _ in COLUMNS[1:]]
        lines.append("| " + " | ".join(vals) + " |")
    lines.append("")
    lines.append("## Діагностика запусків")
    lines.append("")
    for name, st in meta["stats"].items():
        lines.append(f"* **{name}**: " + ", ".join(f"{k}={fmt(v) if isinstance(v, float) else v}"
                                                   for k, v in st.items() if not isinstance(v, list)))
    (out_dir / "vio_results.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def plot_sequence(name, ref, curves, out_png: Path, scale_log=None) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ncols = 2 if scale_log else 1
    fig, axes = plt.subplots(1, ncols, figsize=(7 * ncols, 6))
    axes = np.atleast_1d(axes)
    ax = axes[0]
    if curves:
        t_lo = min(tr.timestamps[0] for tr, _ in curves.values())
        t_hi = max(tr.timestamps[-1] for tr, _ in curves.values())
        m = (ref.timestamps >= t_lo) & (ref.timestamps <= t_hi)
    else:
        m = np.ones(ref.num_poses, bool)
    ax.plot(ref.positions_xyz[m, 0], ref.positions_xyz[m, 1], color="black", lw=2, label="Еталон (GT)")
    styles = {"vo_sim3": ("tab:blue", "--"), "vio_se3_all": ("tab:red", "-"), "vo_se3": ("tab:gray", ":")}
    for key, (traj, label) in curves.items():
        color, ls = styles.get(key, ("tab:green", "-"))
        ax.plot(traj.positions_xyz[:, 0], traj.positions_xyz[:, 1], color=color, ls=ls, lw=1.3, label=label)
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_title(f"{name}: вигляд згори")
    ax.axis("equal")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    if scale_log:
        t, s, s_true = scale_log
        ax2 = axes[1]
        ax2.plot(t, s, color="tab:red", label="exp(λ) з VIO")
        if s_true is not None:
            for j, (ta, tb, sv) in enumerate(zip(*s_true)):
                ax2.hlines(sv, ta, tb, color="black", ls="--", lw=1.5,
                           label="Sim(3)-масштаб сесії VO (з еталону, лише для перевірки)" if j == 0 else None)
        ax2.set_xlabel("час, с")
        ax2.set_ylabel("метрів на одиницю VO")
        ax2.set_yscale("log")
        ax2.set_title("Оцінка масштабу монокулярної VO")
        ax2.grid(alpha=0.3, which="both")
        ax2.legend(fontsize=8)
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------- main
def git_rev(path: Path) -> str:
    try:
        rev = subprocess.run(["git", "-C", str(path), "rev-parse", "--short", "HEAD"],
                             capture_output=True, text=True, check=True).stdout.strip()
        # Only code that affects the numbers counts as "dirty" (not e.g. thesis drafts).
        spec = ["--", "src", "tests"] if path == VO_UAV else ["--", "scripts", "vo-uav"]
        dirty = subprocess.run(["git", "-C", str(path), "status", "--porcelain", "--untracked-files=no", *spec],
                               capture_output=True, text=True).stdout.strip()
        return rev + ("-dirty" if dirty else "")
    except Exception:
        return "unknown"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sequences", nargs="+", default=DEFAULT_SEQUENCES)
    ap.add_argument("--datasets", type=Path, default=REPO_ROOT / "Datasets")
    ap.add_argument("--out", type=Path, default=REPO_ROOT / "output")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--no-legacy", action="store_true", help="skip the legacy src/vo.py rows")
    args = ap.parse_args()

    rows: list[dict] = []
    all_stats: dict[str, dict] = {}
    for name in args.sequences:
        print(f"\n=== {name} ===")
        seq = load_sequence(name, root=args.datasets)
        t0 = int(seq.cam_t_ns[0])
        n_frames = len(seq) if args.max_frames is None else min(len(seq), args.max_frames)
        ref = gt_camera_trajectory(seq, t0)
        dev = name in DEV_SEQUENCES

        res = run_sequence(seq, fe_cfg=FrontendConfig(), vio_cfg=VioConfig(), max_frames=args.max_frames)
        st = res.stats
        all_stats[name] = st
        print("  stats:", {k: v for k, v in st.items() if not isinstance(v, list)})

        vo_t, vo_p, vo_R = res.vo.arrays()
        vio_t, vio_p, vio_R = res.vio.arrays()
        vo_traj = to_evo(vo_t, vo_p, vo_R, t0)
        vio_traj = to_evo(vio_t, vio_p, vio_R, t0)
        common = np.intersect1d(vo_traj.timestamps.round(6), vio_traj.timestamps.round(6))
        vo_c, vio_c = subset(vo_traj, common), subset(vio_traj, common)

        vo_ms = st["vo_ms_per_frame"]
        vio_ms = st["vo_ms_per_frame"] + st["ekf_ms_per_frame"]
        base = {"sequence": name, "dev_sequence": dev}

        def add(key, traj, sim3, ms, coverage, notes=""):
            if traj.num_poses < 10:
                rows.append({**base, "method": METHOD_LABELS[key][0], "alignment": METHOD_LABELS[key][1],
                             "notes": "немає даних (не ініціалізовано)"})
                return None
            e = evaluate(ref, traj, sim3=sim3, rpe=True)
            row = {**base, "method": METHOD_LABELS[key][0], "alignment": METHOD_LABELS[key][1],
                   "ate_rmse_m": e["ate_rmse_m"], "rpe1_m": e["rpe1_m"], "rpe10_m": e["rpe10_m"],
                   "scale_err_pct": float("nan") if sim3 else e["scale_err_pct"],
                   "drift_pct": e["drift_pct"], "coverage_pct": 100.0 * coverage,
                   "fps": 1000.0 / ms if ms > 0 else float("nan"), "ms_per_frame": ms,
                   "n_eval": e["n"], "notes": notes}
            rows.append(row)
            print(f"  {key:18s} ATE={e['ate_rmse_m']:.3f} m  RPE1={e['rpe1_m']:.3f}  RPE10={e['rpe10_m']:.3f}  "
                  f"s*={e['sim3_scale']:.4f}  n={e['n']}")
            return e

        e_vo_sim3 = add("vo_sim3", vo_c, True, vo_ms, len(common) / n_frames)
        add("vo_se3", vo_c, False, vo_ms, len(common) / n_frames)
        add("vio_se3", vio_c, False, vio_ms, len(common) / n_frames)
        e_vio_all = add("vio_se3_all", vio_traj, False, vio_ms, vio_traj.num_poses / n_frames)

        if not args.no_legacy:
            for key, rev in (("legacy_fixed_sim3", None), ("legacy_buggy_sim3", LEGACY_BUGGY_REV)):
                print(f"  running {key} ...")
                lt, lp, lms = run_legacy(seq, rev, args.max_frames)
                ltraj = to_evo(lt, lp, [np.eye(3)] * len(lp), t0)  # legacy VO outputs positions only
                e = evaluate(ref, ltraj, sim3=True, rpe=False)
                rows.append({**base, "method": METHOD_LABELS[key][0], "alignment": METHOD_LABELS[key][1],
                             "ate_rmse_m": e["ate_rmse_m"], "coverage_pct": 100.0 * len(lt) / n_frames,
                             "fps": 1000.0 / lms, "ms_per_frame": lms, "n_eval": e["n"],
                             "notes": "лише положення (без орієнтації) -> RPE не рахується"})
                print(f"  {key:18s} ATE={e['ate_rmse_m']:.3f} m (Sim3, s*={e['sim3_scale']:.4f})")

        # Scale-over-time panel: VIO estimate vs per-session Sim(3) scale (GT used only for this check).
        scale_log = None
        if res.vio_log:
            lt = np.array([(l[0] - t0) * 1e-9 for l in res.vio_log])
            ls = np.exp(np.array([l[2] for l in res.vio_log]))
            sess_t, sess_e, sess_s = [], [], []
            sessions = np.array([f.session for f in res.vo_frames if f.ok])
            for k in np.unique(sessions):
                m = sessions == k
                if m.sum() < 20:
                    continue
                tr = to_evo(vo_t[m], vo_p[m], vo_R[m], t0)
                try:
                    e = evaluate(ref, tr, sim3=True, rpe=False)
                    sess_t.append(tr.timestamps[0])
                    sess_e.append(tr.timestamps[-1])
                    sess_s.append(e["sim3_scale"])
                except Exception:
                    pass
            scale_log = (lt, ls, (sess_t, sess_e, sess_s) if sess_t else None)
        curves = {}
        if e_vo_sim3:
            curves["vo_sim3"] = (e_vo_sim3["aligned"], "VO без IMU, Sim(3)-оракул")
        if e_vio_all:
            curves["vio_se3_all"] = (e_vio_all["aligned"], "VIO, лише SE(3)")
        plot_sequence(name, ref, curves, args.out / "plots" / f"{name}_topdown.png", scale_log)

    meta = {
        "date_utc": datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC"),
        "repo_commit": git_rev(REPO_ROOT),
        "vo_uav_commit": git_rev(VO_UAV),
        "machine": f"{platform.machine()} / {platform.system()} {platform.release()} / Python {platform.python_version()}",
        "frontend_config": FrontendConfig().__dict__,
        "vio_config": VioConfig().__dict__,
        "sequences": args.sequences,
        "max_frames": args.max_frames,
        "stats": all_stats,
    }
    write_tables(rows, args.out, meta)
    (args.out / "vio_run_meta.json").write_text(json.dumps(meta, indent=2, default=str), encoding="utf-8")
    print(f"\nWrote {args.out / 'vio_results.md'}, {args.out / 'vio_results.csv'}, plots in {args.out / 'plots'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
