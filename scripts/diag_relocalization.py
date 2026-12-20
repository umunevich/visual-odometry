"""Dev diagnostic (EuRoC): are relocalisations geometrically right? For every VO session, Sim(3)
fit to GT; a wrong relocalisation shows up as a large residual of the session it returned to.
GT only for analysis."""
import sys, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vo-uav"))
from src.vio.euroc import load_sequence
from src.vio.pipeline import run_sequence
from src.vio.frontend import FrontendConfig
from src.vio import live
name = sys.argv[1]
seq = load_sequence(name)
for on in (False, True):
    r = run_sequence(seq, fe_cfg=FrontendConfig(reloc_enabled=on), run_vio=False, log=lambda m: None)
    fr = [f for f in r.vo_frames if f.ok]
    sess = np.array([f.session for f in fr]); st = np.array([f.state for f in fr])
    t, p, _ = r.vo.arrays(); g, ok = live.gt_camera_centres(seq, t)
    rows = []
    for k in np.unique(sess):
        m = (sess == k) & ok
        if m.sum() < 15: continue
        s, R, tr = live.align(p[m], g[m], with_scale=True)
        e = np.linalg.norm((s * (R @ p[m].T)).T + tr - g[m], axis=1)
        rows.append((k, m.sum(), int(np.sum(st[sess == k] == "relocalized")), np.sqrt(np.mean(e**2)), np.ptp(g[m], axis=0).max()))
    rows = np.array(rows)
    tot = rows[:, 1].sum()
    w = np.sum(rows[:, 1] * rows[:, 3]) / tot
    print(f"{name:16s} reloc={on!s:5s} sessions={r.stats['vo_sessions']:3d} relocs={r.stats['vo_relocalizations']:3d} "
          f"ok={r.stats['vo_ok_frames']:4d} frames in sessions>=15: {int(tot)}  longest session frames={int(rows[:,1].max())}  "
          f"frame-weighted per-session Sim3 RMSE={w:.3f} m")
    if on:
        for k, n, nr, e, ext in rows[rows[:, 2] > 0]:
            print(f"    s{int(k)}: frames={int(n)} relocs={int(nr)} Sim3 RMSE={e:.3f} m over extent {ext:.1f} m")
