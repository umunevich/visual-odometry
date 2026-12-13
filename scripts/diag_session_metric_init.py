"""Dev diagnostic (EuRoC only): per metric session init, compare the filter's scale right after the
init with the session's Sim(3) scale from GT. GT is used only for this analysis."""
import re, sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vo-uav"))
from src.vio.euroc import load_sequence
from src.vio.pipeline import run_sequence, VioConfig
from src.vio import live
for name in sys.argv[1:]:
    seq = load_sequence(name)
    logs = []
    res = run_sequence(seq, vio_cfg=VioConfig(session_metric_init=True), log=lambda m: logs.append(m) if "metric init" in m else None)
    sess = np.array([f.session for f in res.vo_frames if f.ok])
    t, p, _ = res.vo.arrays()
    gt, valid = live.gt_camera_centres(seq, t)
    for m in logs:
        k = int(re.search(r"session (\d+)", m).group(1))
        sc = float(re.search(r"scale=([\d.]+)", m).group(1))
        mv, sg = map(float, re.search(r"imu_moved=([\d.]+)±([\d.]+)", m).groups())
        gap = float(re.search(r"gap=([\d.]+)", m).group(1))
        acc = "True" in m
        sel = (sess == k) & valid
        if sel.sum() < 15:
            true = float("nan")
        else:
            true = live.align(p[sel], gt[sel], with_scale=True)[0]
        err = 100 * (sc / true - 1) if true == true else float("nan")
        print(f"{name:16s} s{k:<3d} gap={gap:5.2f} moved={mv:.3f} rel_sigma={sg / mv:6.2f} acc={acc!s:5s} "
              f"n={sel.sum():4d} scale_err_after_init={err:+8.1f}%")
