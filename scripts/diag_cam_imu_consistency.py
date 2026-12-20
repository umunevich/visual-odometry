#!/usr/bin/env python3
"""Sanity check of the camera-IMU calibration as loaded: the VO rotation between consecutive tracked
frames vs the gyro rotation mapped through R_BC (no GT). Also scans a time offset. Large residuals
or a non-zero best offset would point to a loader / calibration error rather than the estimator.

    python scripts/diag_cam_imu_consistency.py room1
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vo-uav"))
from src.vio import so3  # noqa: E402
from src.vio.euroc import imu_segment, load_sequence  # noqa: E402
from src.vio.frontend import FrontendConfig  # noqa: E402
from src.vio.pipeline import run_sequence  # noqa: E402

name = sys.argv[1]
seq = load_sequence(name)
fe = FrontendConfig(parallax_ref_focal_px=458.0) if seq.cam.model == "equidistant" else FrontendConfig()
res = run_sequence(seq, fe_cfg=fe, run_vio=False, log=lambda m: None)
fr, t = res.vo_frames, seq.cam_t_ns
R_bc = seq.cam.R_BC
for off_ms in (-20, -10, -5, 0, 5, 10, 20):
    err, ang = [], []
    for i in range(1, len(fr)):
        a, b = fr[i - 1], fr[i]
        if not (a.ok and b.ok and a.session == b.session):
            continue
        t0, t1 = int(t[i - 1]) + off_ms * 1_000_000, int(t[i]) + off_ms * 1_000_000
        if t0 < seq.imu.t_ns[0] or t1 > seq.imu.t_ns[-1]:
            continue
        dts, gyr, _ = imu_segment(seq.imu, t0, t1)
        dR = np.eye(3)
        for dt, w in zip(dts, gyr):
            dR = dR @ so3.exp(w * dt)
        R_vo = a.R_wc.T @ b.R_wc                      # camera_{i} in camera_{i-1}
        R_imu = R_bc.T @ dR @ R_bc
        if np.linalg.norm(so3.log(R_vo)) < np.radians(1.0):
            continue
        err.append(np.degrees(np.linalg.norm(so3.log(R_imu.T @ R_vo))))
        ang.append(np.degrees(np.linalg.norm(so3.log(R_vo))))
    print(f"{name} offset {off_ms:+3d} ms: pairs={len(err)} median rot residual {np.median(err):.3f} deg "
          f"(median frame rotation {np.median(ang):.2f} deg)")
