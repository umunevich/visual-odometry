#!/usr/bin/env python3
"""Stage 2: learned gyroscope correction, leave-one-sequence-out on EuRoC.

For every test sequence S, a GyroCorrector is trained only on the other sequences
(ground-truth orientation of the *training* sequences provides the targets; early
stopping uses the last 15 % of each training sequence). S is never seen in training.
Three seeds per fold.

Gyro variants compared on S:
  raw          measured gyro
  const_bias   raw minus the mean GT gyro bias of the training sequences (simple calibration)
  nn           network output (causal: uses only past IMU samples)

Metrics:
  * open-loop attitude from integrating the gyro alone, starting at the GT attitude:
    AOE (RMSE of orientation error), AYE (RMSE of yaw error), ROE10 (mean drift per 10 s)
  * VIO (same pipeline and hyper-parameters as stage 1) with each gyro variant:
    ATE RMSE (SE(3) alignment only), RPE 10 m drift, scale error.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "vo-uav"))
sys.path.insert(0, str(REPO_ROOT / "scripts"))

import run_vio_eval as rve  # noqa: E402
from src.vio.euroc import ImuData, load_sequence  # noqa: E402
from src.vio.gyro_nn import (  # noqa: E402
    GyroCorrector, TrainConfig, attitude_errors, build_imu_gt, correct_gyro, integrate_gyro, train_model,
)
from src.vio.pipeline import run_sequence  # noqa: E402

SEQUENCES = rve.DEFAULT_SEQUENCES


def vio_metrics(seq, gyro: np.ndarray) -> dict:
    s2 = dataclasses.replace(seq, imu=ImuData(seq.imu.t_ns, gyro, seq.imu.acc))
    res = run_sequence(s2, log=lambda *a: None)
    t0 = int(seq.cam_t_ns[0])
    ref = rve.gt_camera_trajectory(seq, t0)
    t, p, R = res.vio.arrays()
    if len(t) < 10:
        return {"vio_ate_m": float("nan"), "vio_drift_pct": float("nan"), "vio_scale_err_pct": float("nan"),
                "vio_bg_final": None}
    e = rve.evaluate(ref, rve.to_evo(t, p, R, t0), sim3=False)
    return {
        "vio_ate_m": e["ate_rmse_m"],
        "vio_drift_pct": e["drift_pct"],
        "vio_scale_err_pct": e["scale_err_pct"],
        "vio_bg_final": res.stats["vio_final_bg"],
        "vio_init_s": res.stats["vio_init_time_s"],
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sequences", nargs="+", default=SEQUENCES)
    ap.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    ap.add_argument("--out", type=Path, default=REPO_ROOT / "output/gyro_nn")
    ap.add_argument("--reuse-models", action="store_true", help="load saved models instead of training")
    ap.add_argument("--no-vio", action="store_true")
    args = ap.parse_args()

    torch.set_num_threads(4)
    torch.use_deterministic_algorithms(True)
    (args.out / "models").mkdir(parents=True, exist_ok=True)
    (args.out / "plots").mkdir(parents=True, exist_ok=True)

    seqs = {n: load_sequence(n) for n in args.sequences}
    data = {n: build_imu_gt(s) for n, s in seqs.items()}
    rows: list[dict] = []
    train_info: dict = {}

    for test in args.sequences:
        print(f"\n=== test sequence {test} (trained on the other {len(args.sequences) - 1}) ===")
        train_names = [n for n in args.sequences if n != test]
        seq, d = seqs[test], data[test]
        g_full, a_full = seq.imu.gyro, seq.imu.acc
        in_gt = np.isin(seq.imu.t_ns, d.t_ns)
        b_train = np.mean([data[n].gt_bias_g for n in train_names], axis=0)

        variants: dict[str, np.ndarray] = {"raw": g_full, "const_bias": g_full - b_train}
        for seed in args.seeds:
            path = args.out / "models" / f"{test}_seed{seed}.pt"
            if args.reuse_models and path.is_file():
                model = GyroCorrector()
                model.load_state_dict(torch.load(path))
            else:
                t0 = time.time()
                model, info = train_model([data[n] for n in train_names], TrainConfig(seed=seed),
                                          log=lambda *a: None)
                torch.save(model.state_dict(), path)
                info["train_s"] = time.time() - t0
                info["train_sequences"] = train_names
                train_info[f"{test}_seed{seed}"] = info
                print(f"  seed {seed}: trained in {info['train_s']:.0f}s, best step {info['best_step']}, "
                      f"val {info['best_val']:.4f}")
            tic = time.perf_counter()
            variants[f"nn_seed{seed}"] = correct_gyro(model, g_full, a_full)
            infer_ms = 1000 * (time.perf_counter() - tic)
            print(f"  seed {seed}: inference over {len(g_full)} samples took {infer_ms:.0f} ms")

        yaw_curves = {}
        for name, gyro in variants.items():
            g = gyro[in_gt]
            R_est = integrate_gyro(d.R_gt[0], g, d.dt)
            att = attitude_errors(R_est, d.R_gt, d.t_ns)
            if name in ("raw", "const_bias", "nn_seed0"):
                yaw_gt = np.arctan2(d.R_gt[:, 1, 0], d.R_gt[:, 0, 0])
                yaw_est = np.arctan2(R_est[:, 1, 0], R_est[:, 0, 0])
                yaw_curves[name] = np.degrees(np.angle(np.exp(1j * (yaw_est - yaw_gt))))
            row = {"sequence": test, "variant": name, **att}
            if not args.no_vio:
                row.update(vio_metrics(seq, gyro))
            rows.append(row)
            print(f"  {name:12s} AOE={att['aoe_deg']:7.2f}°  AYE={att['aye_deg']:7.2f}°  "
                  f"ROE10={att['roe10_deg']:6.2f}°" + ("" if args.no_vio else
                  f"  | VIO ATE={row['vio_ate_m']:.3f} m drift={row['vio_drift_pct']:.1f}% "
                  f"scale={row['vio_scale_err_pct']:+.1f}%"))

        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(9, 4))
        tt = (d.t_ns - d.t_ns[0]) * 1e-9
        labels = {"raw": "сирий гіроскоп", "const_bias": "мінус стале зміщення (з тренувальних)",
                  "nn_seed0": "NN (seed 0)"}
        for k, v in yaw_curves.items():
            ax.plot(tt, v, label=labels[k])
        ax.set_xlabel("час, с")
        ax.set_ylabel("похибка курсу, °")
        ax.set_title(f"{test}: інтегрування лише гіроскопа (тестова послідовність, не бачена мережею)")
        ax.grid(alpha=0.3)
        ax.legend()
        fig.tight_layout()
        fig.savefig(args.out / "plots" / f"{test}_yaw_error.png", dpi=150)
        plt.close(fig)

    write_outputs(rows, train_info, args)
    return 0


def agg(rows, seq, prefix, key):
    vals = [r[key] for r in rows if r["sequence"] == seq and r["variant"].startswith(prefix)]
    vals = [v for v in vals if v is not None and np.isfinite(v)]
    if not vals:
        return "—"
    if len(vals) == 1:
        return f"{vals[0]:.3f}" if key.startswith("vio_ate") else f"{vals[0]:.2f}"
    m, s = float(np.mean(vals)), float(np.std(vals))
    return (f"{m:.3f} ± {s:.3f}" if key.startswith("vio_ate") else f"{m:.2f} ± {s:.2f}")


def write_outputs(rows, train_info, args):
    keys = ["sequence", "variant", "aoe_deg", "aye_deg", "roe10_deg", "final_deg",
            "vio_ate_m", "vio_drift_pct", "vio_scale_err_pct", "vio_init_s"]
    with (args.out / "gyro_nn_results.csv").open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    (args.out / "train_info.json").write_text(json.dumps(
        {"train_config": dataclasses.asdict(TrainConfig()), "runs": train_info,
         "repo_commit": rve.git_rev(REPO_ROOT), "vo_uav_commit": rve.git_rev(REPO_ROOT / "vo-uav"),
         "torch": torch.__version__}, indent=2, default=str), encoding="utf-8")

    lines = ["# Етап 2: корекція гіроскопа нейромережею (leave-one-sequence-out)", "",
             "Кожна тестова послідовність **не використовувалась** у навчанні своєї моделі "
             "(навчання на 4 інших; рання зупинка — за останніми 15 % тренувальних послідовностей). "
             f"NN: середнє ± std за {len(args.seeds)} сідами. "
             "«Стале зміщення» = середнє еталонне зміщення гіроскопа тренувальних послідовностей.", "",
             "## Лише гіроскоп (відкрите інтегрування орієнтації від еталонного початку)", "",
             "| Послідовність | Варіант | AOE, ° | AYE (курс), ° | Дрейф за 10 с, ° |", "|---|---|---|---|---|"]
    names = {"raw": "сирий", "const_bias": "мінус стале зміщення", "nn": "NN"}
    seqs = list(dict.fromkeys(r["sequence"] for r in rows))
    for s in seqs:
        for pre in ("raw", "const_bias", "nn"):
            lines.append(f"| {s} | {names[pre]} | {agg(rows, s, pre, 'aoe_deg')} | "
                         f"{agg(rows, s, pre, 'aye_deg')} | {agg(rows, s, pre, 'roe10_deg')} |")
    if any("vio_ate_m" in r for r in rows):
        lines += ["", "## VIO (той самий конвеєр, що й на етапі 1; вирівнювання лише SE(3))", "",
                  "| Послідовність | Гіроскоп | ATE RMSE, м | Дрейф, % | Похибка масштабу, % |", "|---|---|---|---|---|"]
        for s in seqs:
            for pre in ("raw", "const_bias", "nn"):
                lines.append(f"| {s} | {names[pre]} | {agg(rows, s, pre, 'vio_ate_m')} | "
                             f"{agg(rows, s, pre, 'vio_drift_pct')} | {agg(rows, s, pre, 'vio_scale_err_pct')} |")
    (args.out / "gyro_nn_results.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"\nWrote {args.out / 'gyro_nn_results.md'}")


if __name__ == "__main__":
    raise SystemExit(main())
