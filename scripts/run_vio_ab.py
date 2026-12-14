#!/usr/bin/env python3
"""A/B comparison of VIO configurations on EuRoC (development tool).

Runs the same sequences with several ``VioConfig`` variants and reports the VIO
metrics of ``run_vio_eval.py`` (evo, SE(3) only, all frames after initialisation).
Ground truth is used only for the metrics.

Example:
    python scripts/run_vio_ab.py --variant base:session_metric_init=False \
        --variant metric:session_metric_init=True --out output/dev/session_metric_init

Keys prefixed with ``fe_`` go to FrontendConfig (e.g. ``fe_reloc_enabled=True``).
The special key ``noise_seed`` adds Gaussian image noise (sigma = 1 grey level) with that
seed, e.g. ``--variant n1:noise_seed=1 --variant n2:noise_seed=2``, to measure how sensitive the
results are to a minimal perturbation of the same recording.
"""

from __future__ import annotations

import argparse
import ast
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "vo-uav"))
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import run_vio_eval as rve  # noqa: E402
from src.vio.euroc import load_sequence  # noqa: E402
from src.vio.frontend import FrontendConfig  # noqa: E402
from src.vio.pipeline import VioConfig, run_sequence  # noqa: E402

EUROC_ALL = ["MH_01_easy", "MH_02_easy", "MH_03_medium", "MH_04_difficult", "MH_05_difficult",
             "V1_01_easy", "V1_02_medium", "V1_03_difficult", "V2_01_easy", "V2_02_medium",
             "V2_03_difficult"]


def parse_variant(text: str) -> tuple[str, dict]:
    name, _, rest = text.partition(":")
    overrides = {}
    for item in filter(None, rest.split(",")):
        k, _, v = item.partition("=")
        overrides[k.strip()] = ast.literal_eval(v.strip())
    return name, overrides


def run_one(job: tuple[str, str, dict, str]) -> dict:
    seq_name, variant, overrides, datasets = job
    overrides = dict(overrides)
    noise_seed = overrides.pop("noise_seed", None)
    fe_overrides = {k[3:]: overrides.pop(k) for k in list(overrides) if k.startswith("fe_")}
    seq = load_sequence(seq_name, root=Path(datasets))
    if noise_seed is not None:
        # Gaussian noise of sigma = 1 grey level (below the sensor's own noise) with a fixed seed:
        # the same recording, minimally perturbed. Measures the noise floor of an A/B comparison.
        import numpy as np
        load = seq.load_image

        def noisy(i, _load=load, _seed=int(noise_seed)):
            img = _load(i).astype(np.float32)
            img += np.random.default_rng((_seed, i)).normal(0.0, 1.0, img.shape).astype(np.float32)
            return np.clip(np.rint(img), 0, 255).astype(np.uint8)

        seq.load_image = noisy
    t0 = int(seq.cam_t_ns[0])
    res = run_sequence(seq, fe_cfg=FrontendConfig(**fe_overrides), vio_cfg=VioConfig(**overrides), log=lambda _m: None)
    row = {"sequence": seq_name, "variant": variant,
           **{k: v for k, v in res.stats.items() if not isinstance(v, list)}}
    t, p, R = res.vio.arrays()
    if len(t) < 10:
        return {**row, "ate_rmse_m": None}
    e = rve.evaluate(rve.gt_camera_trajectory(seq, t0), rve.to_evo(t, p, R, t0), sim3=False, rpe=True)
    return {**row, "ate_rmse_m": e["ate_rmse_m"], "scale_err_pct": e["scale_err_pct"],
            "drift_pct": e["drift_pct"], "coverage_pct": 100.0 * len(t) / len(seq)}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--variant", action="append", required=True, help="name:key=value,key=value")
    ap.add_argument("--sequences", nargs="+", default=EUROC_ALL)
    ap.add_argument("--datasets", type=Path, default=REPO_ROOT / "Datasets")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--workers", type=int, default=4)
    args = ap.parse_args()

    variants = [parse_variant(v) for v in args.variant]
    jobs = [(s, n, o, str(args.datasets)) for s in args.sequences for n, o in variants]
    with ProcessPoolExecutor(args.workers) as ex:
        rows = list(ex.map(run_one, jobs))

    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "ab_results.json").write_text(json.dumps(
        {"variants": dict(variants), "repo_commit": rve.git_rev(REPO_ROOT),
         "vo_uav_commit": rve.git_rev(REPO_ROOT / "vo-uav"), "rows": rows}, indent=1, default=float))

    def f(x, d=3):
        return "—" if x is None else f"{x:.{d}f}"

    names = [n for n, _ in variants]
    lines = ["| Послідовність | " + " | ".join(f"{n}: ATE, м | {n}: масштаб, %" for n in names) + " |",
             "|---|" + "---|---|" * len(names)]
    by = {(r["sequence"], r["variant"]): r for r in rows}
    for s in args.sequences:
        cells = []
        for n in names:
            r = by[(s, n)]
            cells += [f(r.get("ate_rmse_m")), f(r.get("scale_err_pct"), 1)]
        lines.append(f"| {s} | " + " | ".join(cells) + " |")
    table = "\n".join(lines)
    (args.out / "ab_results.md").write_text(table + "\n", encoding="utf-8")
    print(table)


if __name__ == "__main__":
    main()
