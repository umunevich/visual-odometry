#!/usr/bin/env python3
"""Summarise a paired, multi-seed A/B from run_vio_ab.py.

Variants are named ``<group>_n<seed>`` (e.g. ``base_n3``, ``gyro_n3``). For every sequence:
median and range of ATE per group, number of divergent runs (|scale error| > 50 %), and the
paired comparison of two groups on identical perturbations (same noise seed).

    python scripts/summarize_ab.py output/dev/gyro_aided_klt_paired --groups base gyro
"""

from __future__ import annotations

import argparse
import json
import re
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

DIVERGED_SCALE_PCT = 50.0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("ab_dir", type=Path)
    ap.add_argument("--groups", nargs=2, required=True, metavar=("A", "B"))
    args = ap.parse_args()
    a, b = args.groups

    rows = json.loads((args.ab_dir / "ab_results.json").read_text())["rows"]
    data: dict = defaultdict(dict)  # (seq, group) -> {seed: row}
    for r in rows:
        m = re.fullmatch(r"(.+)_n(\d+)", r["variant"])
        if m:
            data[(r["sequence"], m.group(1))][int(m.group(2))] = r
    seqs = list(dict.fromkeys(r["sequence"] for r in rows))

    def ate(r):
        return np.inf if r.get("ate_rmse_m") is None else r["ate_rmse_m"]

    def diverged(r):
        return r.get("scale_err_pct") is None or abs(r["scale_err_pct"]) > DIVERGED_SCALE_PCT

    lines = [
        f"# A/B: `{a}` vs `{b}` (парні прогони з однаковим збуренням кадрів)",
        "",
        f"ATE RMSE, м (SE(3), усі кадри після ініціалізації VIO): медіана [мін – макс] за seed. "
        f"«Розбіжності» — прогони з |похибкою масштабу| > {DIVERGED_SCALE_PCT:.0f} %. "
        f"«{b} краще» — у скількох парах ATE `{b}` < ATE `{a}`.",
        "",
        f"| Послідовність | {a}: ATE | {b}: ATE | {a}: розбіжності | {b}: розбіжності | {b} краще |",
        "|---|---|---|---|---|---|",
    ]
    pa, pb = [], []
    tot = {a: 0, b: 0}
    n_runs = 0
    for s in seqs:
        ra, rb = data[(s, a)], data[(s, b)]
        seeds = sorted(set(ra) & set(rb))
        xa = np.array([ate(ra[k]) for k in seeds])
        xb = np.array([ate(rb[k]) for k in seeds])
        da = sum(diverged(ra[k]) for k in seeds)
        db = sum(diverged(rb[k]) for k in seeds)
        tot[a] += da
        tot[b] += db
        n_runs += len(seeds)
        pa += list(xa)
        pb += list(xb)

        def cell(x):
            return f"{np.median(x):.2f} [{np.min(x):.2f} – {np.max(x):.2f}]"

        lines.append(f"| {s} | {cell(xa)} | {cell(xb)} | {da}/{len(seeds)} | {db}/{len(seeds)} | "
                     f"{int(np.sum(xb < xa))}/{len(seeds)} |")
    pa, pb = np.array(pa), np.array(pb)
    finite = np.isfinite(pa) & np.isfinite(pb)
    stat = wilcoxon(np.log(pb[finite]), np.log(pa[finite]))
    ratio = float(np.exp(np.median(np.log(pb[finite]) - np.log(pa[finite]))))
    lines += [
        "",
        f"**Разом:** розбіжностей `{a}` {tot[a]}/{n_runs}, `{b}` {tot[b]}/{n_runs}. "
        f"`{b}` краще у {int(np.sum(pb < pa))}/{len(pa)} парах; медіана відношення ATE "
        f"`{b}`/`{a}` = {ratio:.2f}; тест Вілкоксона на log ATE: p = {stat.pvalue:.3g}.",
    ]
    out = "\n".join(lines) + "\n"
    (args.ab_dir / "summary.md").write_text(out, encoding="utf-8")
    print(out)


if __name__ == "__main__":
    main()
