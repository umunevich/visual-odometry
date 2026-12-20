"""Dev diagnostic (EuRoC): accuracy of align_session_known_gravity on real VO sessions with an
*ideal* gravity direction (from the session's GT Sim(3) alignment) and zero biases, for windows of
1-3 s from the session start, vs the session's GT scale. GT only for analysis."""
import sys, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vo-uav"))
from src.vio.euroc import load_sequence, imu_segment
from src.vio.pipeline import run_sequence
from src.vio.initializer import align_session_known_gravity
from src.vio.preintegration import ImuPreintegrator, GRAVITY
from src.vio import live
name = sys.argv[1]
seq = load_sequence(name)
res = run_sequence(seq, run_vio=False, log=lambda m: None)
frames = res.vo_frames
cam_t = seq.cam_t_ns
idx = [i for i, f in enumerate(frames) if f.ok]
by_s = {}
for i in idx:
    by_s.setdefault(frames[i].session, []).append(i)
R_bc, t_bc = seq.cam.R_BC, seq.cam.t_BC
out = {1.0: [], 2.0: [], 3.0: []}
for s, ii in by_s.items():
    if len(ii) < 70: continue
    c = np.array([frames[i].c_w for i in ii]); t = cam_t[ii]
    gt, ok = live.gt_camera_centres(seq, t)
    if ok.sum() < 60: continue
    sc, R, _ = live.align(c[ok], gt[ok], with_scale=True)
    for W in out:
        sel = [k for k in range(0, len(ii), 4) if (t[k] - t[0]) * 1e-9 <= W + 1e-6]
        if (t[sel[-1]] - t[0]) * 1e-9 < W - 0.15: continue
        pre = []
        for a, b in zip(sel[:-1], sel[1:]):
            p = ImuPreintegrator(); p.integrate_batch(*imu_segment(seq.imu, int(t[a]), int(t[b]))); pre.append(p)
        r = align_session_known_gravity(c[sel], [frames[ii[k]].R_wc for k in sel], pre, R_bc, t_bc, R.T @ GRAVITY)
        if r.ok:
            out[W].append((np.log(r.scale / sc), r.sigma_lam))
for W, v in out.items():
    if not v: continue
    e = np.array(v)
    print(f"{name} W={W:.0f}s n={len(e):3d} |log err| median {np.median(abs(e[:,0])):.2f} p90 {np.percentile(abs(e[:,0]),90):.2f}  bias {np.median(e[:,0]):+.2f}  median err/sigma {np.median(abs(e[:,0])/e[:,1]):.1f}")
