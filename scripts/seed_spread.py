#!/usr/bin/env python3
"""Spread of the frozen VIO (vio-frozen-v1 configuration) over image-noise seeds.

Reads the ``base_n<seed>`` rows of a paired A/B from run_vio_ab.py (sigma = 1 grey level noise,
see its ``noise_seed``) and the unperturbed numbers, and writes a markdown table: per sequence the
unperturbed ATE, the median / min / max over seeds, and how many runs diverged in scale.

    python scripts/seed_spread.py output/dev/gyro_aided_klt_paired output/dev/gyro_aided_klt \\
        --out output/dev/seed_spread.md
"""
from __future__ import annotations

import argparse
import json
import re
from pathlib import Path

import numpy as np

DIVERGED_SCALE_PCT = 50.0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("paired_dir", type=Path, help="A/B with base_n<seed> variants")
    ap.add_argument("plain_dir", type=Path, help="A/B with an unperturbed 'base' variant")
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    rows = json.loads((args.paired_dir / "ab_results.json").read_text())["rows"]
    plain = {r["sequence"]: r for r in json.loads((args.plain_dir / "ab_results.json").read_text())["rows"]
             if r["variant"] == "base"}
    seqs = list(dict.fromkeys(r["sequence"] for r in rows))
    lines = [
        "# Розкид VIO (`vio-frozen-v1`) від мінімального збурення кадрів",
        "",
        "ATE RMSE, м (SE(3), усі кадри після ініціалізації VIO). «Без шуму» — звичайний прогін; далі — по "
        "одному прогону на кожен seed гаусового шуму σ = 1 рівень сірого. «Розбіжності» — |похибка масштабу| "
        f"> {DIVERGED_SCALE_PCT:.0f} %.",
        "",
        "| Послідовність | Без шуму | Медіана за seed | Мін – макс | Розбіжності |",
        "|---|---|---|---|---|",
    ]
    for s in seqs:
        rs = [r for r in rows if r["sequence"] == s and re.fullmatch(r"base_n\d+", r["variant"])]
        x = np.array([r["ate_rmse_m"] for r in rs], float)
        div = sum(abs(r["scale_err_pct"]) > DIVERGED_SCALE_PCT for r in rs)
        lines.append(f"| {s} | {plain[s]['ate_rmse_m']:.2f} | {np.median(x):.2f} | {x.min():.2f} – {x.max():.2f} | "
                     f"{div}/{len(rs)} |")
    out = "\n".join(lines) + "\n"
    args.out.write_text(out, encoding="utf-8")
    print(out)


if __name__ == "__main__":
    main()
