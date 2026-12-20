#!/usr/bin/env python3
"""Held-out evaluation of the frozen VO / VIO on TUM-VI room sequences.

Protocol (fixed before the held-out data are run; see output/tumvi/TUMVI_REPORT.md):

* ``room1`` is the development sequence: it was used only to adapt the loader to TUM-VI
  (equidistant fisheye model, mocap ground truth, 16-bit images) and the evaluation (GT association
  tolerance for 120 Hz mocap). ``room2``..``room6`` are held out and are run once, after the code
  has been frozen with a git tag.
* Configuration: the defaults of ``VioConfig``, and ``FrontendConfig`` with
  ``parallax_ref_focal_px = 458`` (EuRoC's focal length): the pixel parallax thresholds of the
  frontend are angles and are rescaled to the 191 px fisheye focal length. Nothing else differs from
  EuRoC.
* Every sequence is run once unperturbed and once per image-noise seed 1..8 (Gaussian, sigma = 1
  grey level, as ``noise_seed`` in run_vio_ab.py), because a single run is one draw from a wide
  distribution (output/dev/seed_spread.md).
* Metrics as in run_vio_eval.py: VIO ATE RMSE after an SE(3) alignment (metric scale is the
  estimator's) on all VIO frames, scale error of the optimal Sim(3), drift from RPE over 10 m; VO
  ATE after a Sim(3) alignment ("oracle" scale) on all VO frames. Ground truth is used only here.

    python scripts/run_tumvi_eval.py --sequences room2 room3 room4 room5 room6 --out output/tumvi
"""
from __future__ import annotations

import argparse
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "vo-uav"))
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import run_vio_eval as rve  # noqa: E402
from src.vio.euroc import load_sequence  # noqa: E402
from src.vio.frontend import FrontendConfig  # noqa: E402
from src.vio.pipeline import VioConfig, run_sequence  # noqa: E402

HELD_OUT = ["room2", "room3", "room4", "room5", "room6"]
DEV = {"room1"}
SEEDS = list(range(1, 9))
FE_CFG = dict(parallax_ref_focal_px=458.0)
DIVERGED_SCALE_PCT = 50.0


def run_one(job):
    name, seed, datasets, plot_dir = job
    seq = load_sequence(name, root=Path(datasets))
    if seed:
        load = seq.load_image

        def noisy(i, _load=load, _seed=seed):
            img = _load(i).astype(np.float32)
            img += np.random.default_rng((_seed, i)).normal(0.0, 1.0, img.shape).astype(np.float32)
            return np.clip(np.rint(img), 0, 255).astype(np.uint8)

        seq.load_image = noisy
    res = run_sequence(seq, fe_cfg=FrontendConfig(**FE_CFG), vio_cfg=VioConfig(), log=lambda _m: None)
    t0 = int(seq.cam_t_ns[0])
    gt = rve.gt_camera_trajectory(seq, t0)
    st = res.stats
    row = {"sequence": name, "seed": seed, "frames": st["frames"], "vo_ok_frames": st["vo_ok_frames"],
           "vo_sessions": st["vo_sessions"], "vio_init_time_s": st["vio_init_time_s"],
           "vio_updates": st["vio_updates"], "vio_rejected": st["vio_rejected"],
           "vio_realignments": st["vio_realignments"]}
    t, p, R = res.vio.arrays()
    if len(t) >= 10:
        e = rve.evaluate(gt, rve.to_evo(t, p, R, t0), sim3=False, rpe=True)
        row.update(vio_ate_m=e["ate_rmse_m"], vio_scale_err_pct=e["scale_err_pct"], vio_drift_pct=e["drift_pct"],
                   vio_coverage_pct=100.0 * len(t) / len(seq))
        if plot_dir and seed == 0:
            _plot(Path(plot_dir) / f"{name}_vio.png", e, name)
    tv, pv, Rv = res.vo.arrays()
    if len(tv) >= 10:
        e = rve.evaluate(gt, rve.to_evo(tv, pv, Rv, t0), sim3=True, rpe=False)
        row.update(vo_sim3_ate_m=e["ate_rmse_m"], vo_coverage_pct=100.0 * len(tv) / len(seq))
    return row


def _plot(path: Path, e: dict, name: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ref, est = e["ref"].positions_xyz, e["aligned"].positions_xyz
    fig, ax = plt.subplots(figsize=(5, 5))
    ax.plot(ref[:, 0], ref[:, 1], "k-", lw=1, label="mocap (GT)")
    ax.plot(est[:, 0], est[:, 1], "-", lw=1, color="tab:blue", label="VIO (SE(3)-aligned)")
    ax.set_aspect("equal")
    ax.set_xlabel("x, m")
    ax.set_ylabel("y, m")
    ax.set_title(f"{name}: VIO ATE {e['ate_rmse_m']:.2f} m, scale {e['scale_err_pct']:+.0f} %")
    ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=120)
    plt.close(fig)


def _fmt(x, d=2):
    return "—" if x is None or (isinstance(x, float) and not np.isfinite(x)) else f"{x:.{d}f}"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sequences", nargs="+", default=HELD_OUT)
    ap.add_argument("--seeds", type=int, nargs="*", default=SEEDS)
    ap.add_argument("--datasets", type=Path, default=REPO_ROOT / "Datasets")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--workers", type=int, default=5)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    jobs = [(s, k, str(args.datasets), str(args.out / "plots")) for s in args.sequences for k in [0, *args.seeds]]
    with ProcessPoolExecutor(args.workers) as ex:
        rows = list(ex.map(run_one, jobs))
    meta = {"repo_commit": rve.git_rev(REPO_ROOT), "vo_uav_commit": rve.git_rev(REPO_ROOT / "vo-uav"),
            "frontend_overrides": FE_CFG, "seeds": args.seeds, "dev_sequences": sorted(DEV)}
    (args.out / "tumvi_results.json").write_text(json.dumps({**meta, "rows": rows}, indent=1, default=float))

    lines = [
        "| Послідовність | VIO ATE, м (без шуму) | масштаб, % | VIO ATE: медіана [мін – макс] за seed | "
        "розбіжності | VO Sim(3) ATE, м | VO: кадрів з позою, % | сесій VO |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for s in args.sequences:
        r0 = next(r for r in rows if r["sequence"] == s and r["seed"] == 0)
        rs = [r for r in rows if r["sequence"] == s and r["seed"] != 0]
        x = np.array([r.get("vio_ate_m", np.inf) for r in rs], float)
        div = sum(abs(r.get("vio_scale_err_pct", np.inf)) > DIVERGED_SCALE_PCT for r in rs)
        spread = f"{np.median(x):.2f} [{x.min():.2f} – {x.max():.2f}]" if len(x) else "—"
        tag = " (dev)" if s in DEV else ""
        lines.append(f"| {s}{tag} | {_fmt(r0.get('vio_ate_m'))} | {_fmt(r0.get('vio_scale_err_pct'), 1)} | {spread} | "
                     f"{div}/{len(rs)} | {_fmt(r0.get('vo_sim3_ate_m'))} | {_fmt(r0.get('vo_coverage_pct'), 0)} | "
                     f"{r0['vo_sessions']} |")
    table = "\n".join(lines) + "\n"
    (args.out / "tumvi_results.md").write_text(table, encoding="utf-8")
    print(json.dumps(meta))
    print(table)


if __name__ == "__main__":
    main()
