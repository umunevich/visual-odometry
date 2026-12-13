"""Dev diagnostic (EuRoC): at each scale re-acquisition, filter velocity error vs GT and the
filter's own velocity sigma; also the gap since the last accepted VO update. GT for analysis only."""
import sys, numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "vo-uav"))
from src.vio.euroc import load_sequence
from src.vio import pipeline, live
from src.vio.eskf import ErrorStateEKF, V_
name, seed = sys.argv[1], int(sys.argv[2])
seq = load_sequence(name)
if seed:
    load = seq.load_image
    def noisy(i):
        img = load(i).astype(np.float32)
        img += np.random.default_rng((seed, i)).normal(0, 1, img.shape).astype(np.float32)
        return np.clip(np.rint(img), 0, 255).astype(np.uint8)
    seq.load_image = noisy
rec = []
class Rec(ErrorStateEKF):
    def reset_scale(self, lam, sigma):
        rec.append(dict(v=self.v.copy(), sv=float(np.sqrt(np.trace(self.P[V_, V_]))), upd=self.n_updates, t=None))
        super().reset_scale(lam, sigma)
pipeline.ErrorStateEKF = Rec
last = {"upd": 0, "t": None}
upd_t = []
def on_frame(ev):
    for r in rec:
        if r["t"] is None: r["t"] = ev["t_ns"]
res = pipeline.run_sequence(seq, log=lambda m: None, on_frame=on_frame)
# GT velocity of body origin ~ camera centre derivative (fine for this purpose)
gt_t = seq.gt.t_ns if hasattr(seq, "gt") else None
tc = np.array([r["t"] for r in rec])
g0, ok0 = live.gt_camera_centres(seq, tc - 25_000_000)
g1, ok1 = live.gt_camera_centres(seq, tc + 25_000_000)
vgt = (g1 - g0) / 0.05
t0 = int(seq.cam_t_ns[0])
errs = []
for r, vg, ok in zip(rec, vgt, ok0 & ok1):
    if not ok: continue
    e = abs(np.linalg.norm(r["v"]) - np.linalg.norm(vg))  # speed error: frame-invariant lower bound
    errs.append((e, r["sv"]))
    print(f"  t={(r['t']-t0)*1e-9:6.1f}s |speed_err|={e:5.2f} m/s  sigma_v={r['sv']:.3f}  |v_gt|={np.linalg.norm(vg):.2f}")
e = np.array(errs)
print(f"{name} seed={seed}: reacq={len(e)}  median |speed_err|/sigma_v = {np.median(e[:,0]/e[:,1]):.1f}; share |speed_err|>0.3 m/s: {np.mean(e[:,0]>0.3):.2f}")
