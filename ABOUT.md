# About the Project

## Real-Time Monocular Visual Odometry

This project is a web-based **monocular visual odometry (VO)** system. It estimates camera motion in 3D from a **single video stream** or a pre-recorded video file, and visualizes the trajectory in the browser in real time.

The system is designed for scenarios such as UAV flight in GPS-denied environments, but it works with any monocular camera source (webcam, file, etc.).

---

## System Pipeline

The application follows a **client–server** architecture. Perception runs on the Python backend; the Angular frontend handles capture, configuration, and visualization.

```mermaid
flowchart LR
  subgraph Frontend
    A[Camera / Video file] --> B[Frame capture]
    B --> C[Base64 JPEG over WebSocket]
    H[Camera profile selector] --> C
    D[Plotly 3D trajectory]
    E[Coords stream] --> D
  end

  subgraph Backend
    C --> F[Decode frame]
    F --> G[Visual Odometry]
    I[Camera profile YAML] --> G
    G --> J[Pose x,y,z + confidence]
  end

  J --> E
  K[Chessboard calibration API] --> I
```

### Step-by-step flow

1. **Setup (frontend)**  
   The user selects an input mode:
   - **Stream** — live webcam  
   - **From file** — uploaded video  

   Before starting VO, the user must choose a **camera calibration profile** (intrinsic parameters). Profiles can be created via chessboard calibration or loaded from saved YAML files.

2. **Start VO**  
   When the user clicks **Start VO!**, the workspace opens and the frontend connects to:

   `ws://<backend>/ws/vo-stream?config_id=<profile_id>`

3. **Frame loop (request–response)**  
   - The frontend captures a frame, encodes it as JPEG (base64), and sends it over WebSocket.  
   - The backend decodes the image, runs one VO iteration in a worker thread (`asyncio.to_thread`), and replies with JSON:

     `{ "x", "y", "z", "confidence", "tracking" }`

   - The frontend appends the point to a Plotly `scatter3d` trace and sends the next frame.  
   - A watchdog retries the loop if the backend is slow, so tracking does not stall silently.

4. **Configuration storage (backend)**  
   Camera profiles are stored as YAML under `vo-uav/storage/configs/`. Each profile contains intrinsics, optional distortion coefficients, VO tuning parameters, and calibration metadata (resolution, reprojection error, etc.).

---

## Visual Odometry Algorithm

The backend implements a **lightweight incremental monocular VO** pipeline inspired by ideas from PTAM and ORB-SLAM (frame-to-frame tracking, feature replenishment, periodic refresh), optimized for real-time WebSocket inference rather than full SLAM.

### Coordinate system

OpenCV camera coordinates are used internally:

| Axis | Direction |
|------|-----------|
| **X** | Right in the image |
| **Y** | Down in the image |
| **Z** | Forward (into the scene) |

The 3D plot labels match this convention: X (Right), Y (Down), Z (Forward).

### Pinhole camera model

Each frame is processed with a calibrated intrinsic matrix **K**:

$$
K = \begin{bmatrix} f_u & 0 & c_u \\ 0 & f_v & c_v \\ 0 & 0 & 1 \end{bmatrix}
$$

- \(f_u, f_v\) — focal lengths in pixels  
- \(c_u, c_v\) — principal point (optical center) in pixels  

If distortion coefficients are stored in the profile, frames are undistorted with `cv2.undistort` before tracking.

When the live frame resolution differs from the calibration resolution, **K** is scaled to match the incoming frame size so geometry remains consistent.

### Per-frame processing pipeline

```
Input frame (grayscale)
    │
    ├─► Adapt intrinsics K to frame resolution (once)
    ├─► Optional undistortion
    │
    ├─► [Bootstrap] Detect Shi–Tomasi corners (goodFeaturesToTrack)
    │
    └─► For each subsequent frame:
            │
            ├─► 1. Track features: Lucas–Kanade optical flow (pyramidal LK)
            │      + forward–backward consistency check (reject bad tracks)
            │
            ├─► 2. Estimate relative pose (previous → current frame)
            │      ├─ Primary: Essential matrix (RANSAC) + recoverPose
            │      └─ Fallback: Affine partial 2D model (planar / pan motion)
            │
            ├─► 3. Estimate translation scale
            │      ├─ Essential path: median triangulation depth ratio
            │      └─ Affine path: median pixel flow magnitude
            │
            ├─► 4. Integrate pose
            │      R ← R_inc · R
            │      t ← t + R · (t_unit · scale)
            │
            ├─► 5. Replenish features in empty image regions
            │
            ├─► 6. Periodic keyframe refresh (re-detect corners)
            │
            └─► 7. Post-process trajectory (EMA smoothing + outlier step rejection)
```

### Feature detection and tracking

- **Detection:** Shi–Tomasi corners via `cv2.goodFeaturesToTrack`.  
- **Tracking:** Pyramidal Lucas–Kanade (`cv2.calcOpticalFlowPyrLK`).  
- **Outlier rejection:** Forward–backward flow — a track is kept only if tracking forward and then backward returns to the original location within a pixel threshold.  
- **Replenishment:** When the tracked set shrinks, new corners are detected in regions not occupied by existing tracks (similar in spirit to ORB-SLAM’s “generous spawning” policy).

### Pose estimation

**Primary method — Essential matrix**

For matched 2D points \(\mathbf{x}_1, \mathbf{x}_2\) in two consecutive frames:

1. Estimate **E** with RANSAC: `cv2.findEssentialMat`  
2. Decompose motion: `cv2.recoverPose` → relative rotation **R** and translation direction **t** (unit length)  
3. Accept the solution only if enough inliers pass RANSAC and cheirality checks  

The essential matrix encodes epipolar geometry:

$$
E = [\mathbf{t}]_\times R
$$

**Fallback — Affine partial model**

Webcam motion is often dominated by translation in the image plane, where cheirality checks on **E** can fail. In that case the system falls back to `cv2.estimateAffinePartial2D` (similarity transform in 2D) and maps the result to a 3D translation primarily in the **X–Y** plane, avoiding artificial forward (Z) drift.

### Monocular scale

Monocular VO recovers translation **direction** but not absolute metric scale. The pipeline uses:

- **Triangulation depth ratio** (essential path) — compares median scene depth between consecutive frames  
- **Median optical-flow magnitude** (affine path) — converts pixel displacement to a small normalized step  

A profile-level `absolute_scale` factor controls overall step size. Scale ratios are clamped per frame to limit drift bursts.

**Recovering metric scale (post-hoc)**  
During live VO, absolute meters are unknown. When a EuRoC sequence with ground truth is available, the backend can compute a global scale factor **s** via **Sim(3) alignment** (Umeyama algorithm): align the estimated trajectory to Vicon ground truth, then export a **scaled TUM** file in meters. This is exposed in the **From file** workspace (`Compute global scale`, `Export scaled TUM`) and via `POST /api/trajectory/evaluate`.

### Keyframe refresh and recovery

- Every **N** frames (configurable), features are re-detected to avoid long-baseline tracking failure.  
- If tracking is lost for several consecutive frames, the system **re-bootstraps** on the current frame instead of freezing.  
- Tracking states returned to the frontend: `initializing`, `ok`, `degraded`, `lost`.

### Post-processing

A **pose smoother** applies exponential moving average (EMA) filtering on the cumulative trajectory and rejects unphysically large per-frame jumps. This reduces visual jitter on the 3D plot without replacing the core VO estimator.

### Known limitations

This is a **VO** system, not full **SLAM**. It does **not** include:

- Loop closure or global map optimization  
- Local bundle adjustment (g2o / Ceres)  
- IMU fusion in the live pipeline (an offline EuRoC VIO exists — see [VIO](#visual-inertial-odometry-vio-offline-on-euroc))  

Expect **scale drift** and gradual error accumulation over long paths. Accuracy improves significantly with a **correct camera calibration profile** for the actual device and resolution.

---

## Visual-Inertial Odometry (VIO, offline on EuRoC)

Code: `vo-uav/src/vio/`, evaluation: `scripts/run_vio_eval.py`, results: `output/vio_results.md`.

The live WebSocket VO above is unchanged. For EuRoC (ASL folder format) there is a separate
offline pipeline that fuses the IMU:

| Module | Role |
|--------|------|
| `euroc.py` | ASL loader: `cam0`, `imu0`, ground truth; int64 ns timestamps; intrinsics, radial-tangential distortion, camera→body `T_BS`, IMU noise densities from `sensor.yaml` |
| `frontend.py` | `MonoVO`: Shi–Tomasi + LK (forward–backward) tracking as before, but two-view initialisation, landmark triangulation and per-frame PnP, so the trajectory has one (slowly drifting) scale per VO *session* |
| `preintegration.py` | On-manifold IMU preintegration (Forster et al.) with bias Jacobians and covariance |
| `initializer.py` | VINS-Mono style alignment: gyro bias → velocities, gravity, metric scale (linear) → gravity refinement |
| `eskf.py` | Error-state EKF: p, v, R, b_a, b_g, λ = log(scale) + a stochastic clone of the previous pose. IMU = prediction; VO relative pose (clone → now) = update |
| `pipeline.py` | Runs VO-only and VIO on a sequence with identical frontend |

Why relative VO measurements: the VO pose drifts and is re-initialised after tracking loss with a
different scale. A relative pose between two recent frames only needs the current scale λ; a new
VO session just re-acquires λ from IMU-predicted motion.

Ground truth is used **only for metrics** (and, clearly marked, for the dashed reference line on the
scale plots). Hyper-parameters were chosen on `V1_01_easy`; all other sequences are untouched by tuning.

```bash
pip install -r vo-uav/requirements.txt -r scripts/requirements-eval.txt
python scripts/run_vio_eval.py            # MH_01..03, V1_01..02 → output/vio_results.{md,csv}, output/plots/
cd vo-uav && python -m pytest -q          # unit tests (IMU preintegration, loader, initializer, ESKF)
```

Expected dataset layout (as in the ETH archive): `Datasets/machine_hall/MH_01_easy/mav0/...`,
`Datasets/vicon_room1/V1_01_easy/mav0/...` (only `cam0`, `imu0`, `state_groundtruth_estimate0` are needed).

### Held-out evaluation

The code was frozen (tag `vio-frozen-v1`) before six unseen sequences were downloaded (MH_04, MH_05,
V1_03, V2_01, V2_02, V2_03) and evaluated once. VIO keeps metric scale within ±6 % on four of them
(ATE 0.18–0.70 m) and fails on MH_04 (+81 % scale) and V2_03 (+226 %, worse than VO without scale),
where VO loses tracking often — see `output/heldout/HELDOUT_REPORT.md`.

**Caveat found later (seed spread).** A single run is one draw from a wide distribution. With
Gaussian image noise of σ = 1 grey level (below the sensor's own noise) and 8 seeds, the unchanged
system gives, e.g., V2_01 ATE 0.23–0.90 m (median 0.78 m, vs 0.18 m unperturbed) and V2_03
1.5–785 m; scale diverges (> 50 %) in 7/8 runs on V1_02 and V2_03 — `output/dev/seed_spread.md`.
The held-out numbers above should be read with this in mind.

### Robust scale of new VO sessions (item 2, dev, negative results)

Diagnosis (`output/dev/reacq_aligned/README.md`): a run of short VO sessions leaves the filter
dead-reckoning on the IMU; its velocity drifts, the rule that gives a new session its scale
(IMU-predicted motion / VO motion) turns that into a scale error, and later VO updates confirm it.
Four fixes were implemented, each behind a flag that is **off by default** (behaviour identical to
`vio-frozen-v1`), and compared on paired runs over noise seeds (`scripts/run_vio_ab.py`,
`scripts/summarize_ab.py`):

| Attempt | Flag | Result |
|---|---|---|
| Metric start of a new session from the IMU | `VioConfig.session_metric_init` | worse on V1_01/V2_03; scale after the 4–15 cm baseline 25–70 % off |
| Gyro-aided KLT tracking | `VioConfig.gyro_aided_tracking` | divergences 26 → 15 of 88, ATE not significant (p = 0.11) |
| Joint velocity/scale fit on the first 1–3 s of a session | `VioConfig.reacq_mode="aligned"` | worse (p = 0.017); even with ideal gravity 25–85 % off |
| Relocalisation into the lost session's map (ORB + PnP) | `FrontendConfig.reloc_enabled` | correct but rare; no effect (p = 0.57–0.83) |

Conclusion: on the hard EuRoC sequences the scale instability is a property of loosely coupled
VIO on top of a monocular frontend that restarts often; a tightly coupled filter (e.g. MSCKF) is
the natural next step. Development used all 11 EuRoC sequences, so they all count as seen now.

### Held-out evaluation on TUM-VI (room2–room6, negative result)

`load_sequence` also reads TUM-VI's EuRoC-style export (equidistant fisheye, 120 Hz motion capture);
`room1` was used only to adapt the loader and the evaluation. The code was frozen (tag
`vio-frozen-v2`) and `scripts/run_tumvi_eval.py` ran room2–room6 once, unperturbed and with 8
image-noise seeds. **VIO diverges in scale (> 50 %) in all 45 runs** (unperturbed ATE 0.95–6.02 m,
scale +67…+2056 %) and is worse than VO with oracle scale in 39/40 seeded runs. The camera–IMU
calibration and timing were checked independently of GT (gyro vs VO rotation: 0.11° residual,
best offset 0 ms). Likely cause: fast handheld motion (~67°/s vs ~29°/s on EuRoC V1_01), VO has a
pose in only 28–72 % of frames, and the filter's scale is re-acquired from IMU dead reckoning —
see `output/tumvi/TUMVI_REPORT.md`.

### Learned gyro correction (stage 2, experimental)

`vo-uav/src/vio/gyro_nn.py` — a small causal 1-D CNN that corrects raw gyro readings, trained on
orientation increments (Brossard et al., 2020) with a leave-one-sequence-out split
(`scripts/run_gyro_nn_eval.py`). On EuRoC it removes the gyro bias but does **not** consistently beat
a constant bias taken from the training sequences, and it does not consistently improve the VIO —
see `output/gyro_nn/GYRO_NN_REPORT.md`.

---

## Camera Calibration

Accurate intrinsics are required for reliable geometry. Wrong \(f_u, f_v, c_u, c_v\) leads to incorrect epipolar constraints, bad scale, and distorted trajectories (especially along the forward axis).

### User workflow

1. Print a **chessboard pattern** with known square size (measure in millimeters).  
2. Capture **10–30+ photos** with the **same camera** that will run VO:
   - Different angles and distances  
   - Board fully visible, in focus, not motion-blurred  
3. In the frontend, open **Stream** or **From file** tab → click **+** next to the camera profile dropdown.  
4. In the calibration dialog:
   - Enter a **profile name**  
   - Set **inner corner counts** (OpenCV convention — see below)  
   - Enter **square size in mm**  
   - Upload a **folder** or **multiple images**  
5. Click **Run calibration** — the backend returns estimated intrinsics and reprojection error.  
6. Click **Save profile** — stored as YAML and selectable before starting VO.

### Inner corners vs. squares

OpenCV counts **inner corners**, not squares. For a board with 10×7 squares, the inner corner grid is typically **9×6**:

```
┌─┬─┬─┬─┐
├─┼─┼─┼─┤   ← inner corner at each "plus" intersection
├─┼─┼─┼─┤
└─┴─┴─┴─┘
```

### Calibration algorithm (backend)

Implementation: `vo-uav/src/camera_calibration.py`  
API endpoint: `POST /api/configs/calibrate`

**Input:** multipart form with images + `inner_corners_cols`, `inner_corners_rows`, `square_size_mm`.

**Algorithm:**

1. **Build 3D object points**  
   For an \(C \times R\) inner-corner grid, construct a planar grid in the Z = 0 plane:

   $$
   (X, Y, 0) = (j \cdot s,\ i \cdot s,\ 0), \quad j = 0 \ldots C-1,\ i = 0 \ldots R-1
   $$

   where \(s\) is the physical square size in meters.

2. **For each uploaded image**  
   - Decode to grayscale  
   - Detect corners: `cv2.findChessboardCorners` (adaptive threshold + normalized image)  
   - Sub-pixel refine: `cv2.cornerSubPix`  
   - If detection succeeds, append `(object_points, image_points)` pairs  

3. **Validate**  
   Require at least **3** successful detections (more is better).

4. **Optimize intrinsics and distortion**  
   Run OpenCV’s pinhole calibration:

   ```text
   cv2.calibrateCamera(object_points, image_points, image_size, ...)
   ```

   This minimizes **reprojection error** — the RMS pixel distance between observed corner positions and positions projected using the estimated **K** and distortion coefficients.

5. **Output**  
   - \(f_u, f_v, c_u, c_v\) from the camera matrix  
   - Distortion coefficients \((k_1, k_2, p_1, p_2, \ldots)\)  
   - Mean reprojection error (pixels)  
   - Number of images used  
   - Calibration image width and height  

6. **Persist**  
   Saved into a camera profile YAML together with metadata (`source: chessboard`, corner counts, square size, reprojection error). At VO runtime, intrinsics are loaded by `config_id` and scaled if the stream resolution differs from the calibration resolution.

### Interpreting calibration quality

| Reprojection error | Typical quality |
|--------------------|-----------------|
| < 0.5 px | Excellent |
| 0.5 – 1.0 px | Good |
| > 1.5 px | Check board print quality, focus, or corner count settings |

Always calibrate with the **same camera and resolution** used during VO. Using a default dataset profile (e.g. EuRoC) on a laptop webcam will produce approximate but suboptimal trajectories.

---

## EuRoC MAV Dataset

Development and testing of this project rely on the **[EuRoC MAV Dataset](https://www.research-collection.ethz.ch/entities/researchdata/bcaf173e-5dac-484b-bc37-faf97a594f1f)** — a widely used benchmark for visual-inertial odometry and SLAM, published by ETH Zurich (ASL / Robotics and Perception Group).

**Full dataset (download):**  
[https://www.research-collection.ethz.ch/entities/researchdata/bcaf173e-5dac-484b-bc37-faf97a594f1f](https://www.research-collection.ethz.ch/entities/researchdata/bcaf173e-5dac-484b-bc37-faf97a594f1f)

### What the dataset contains

The EuRoC MAV Dataset records flights of a micro aerial vehicle (MAV) equipped with:

| Component | Description |
|-----------|-------------|
| **Stereo cameras** | Two global-shutter cameras (`cam0`, `cam1`), grayscale, typically **752×480** at **20 Hz** |
| **IMU** | ADIS16448, 200 Hz — used by the offline VIO pipeline (`vo-uav/src/vio/`) |
| **Ground truth** | High-accuracy 6-DoF poses from motion capture (Vicon room) or laser tracker (machine hall) |

Sequences are split into two environments:

- **Machine Hall** — industrial hall with metal structures and rich texture  
- **Vicon Room** — smaller room with Vicon motion-capture ground truth  

Each sequence includes timestamped images, IMU data, and ground-truth trajectory files, making EuRoC a standard reference for comparing VO/SLAM accuracy.

### How this project uses EuRoC

1. **Default camera profile**  
   The bundled profile `euroc_default` stores intrinsics for **Machine Hall camera 0** (`cam0`):

   - \(f_u = 458.654\), \(f_v = 457.296\)  
   - \(c_u = 367.215\), \(c_v = 248.375\)  
   - Calibration resolution: **752×480**  

   These values are applied when no user-specific calibration profile is selected. At runtime, intrinsics are scaled if the input video or stream uses a different resolution.

2. **Offline testing (From file mode)**  
   EuRoC image sequences can be converted to video and processed in the **From file** workspace:

   ```bash
   # Example: stitch a folder of EuRoC PNG frames into MP4
   python scripts/make_video.py -i path/to/dataset_frames/ -o euroc_sequence.mp4
   ```

   Upload the resulting video in the frontend, select the EuRoC (or matching) camera profile, and run VO.

3. **Trajectory export and quantitative evaluation**  
   After a **From file** session on a EuRoC video (e.g. `V1_01_easy.mp4`):

   - Select the matching **EuRoC sequence (GT)** in the workspace dropdown.
   - Click **Compute global scale** — backend interpolates ground truth at `cam0` timestamps, runs Sim(3) alignment, returns **s** and **ATE**.
   - **Export TUM** / **Export scaled TUM** — trajectory files compatible with [evo](https://github.com/MichaelGrupp/evo).

   CLI batch evaluation:

   ```bash
   EUROC_DATASETS_PATH=./Datasets python3 scripts/run_vo_eval.py \
     --video Datasets/vicon_room1/V1_01_easy.mp4 \
     --sequence V1_01_easy \
     --tum-out output/V1_01_easy_scaled.txt
   ```

   Docker mounts `./Datasets` at `/datasets` with `EUROC_DATASETS_PATH=/datasets`.

4. **Validation reference**  
   EuRoC ground-truth trajectories allow both **qualitative** comparison (loop shape, turns) and **quantitative** metrics (ATE after Sim(3) alignment). Example on `V1_01_easy`: global scale **s ≈ 0.063**, ATE RMSE **≈ 1.7 m**, **94.9%** of frames in `ok` tracking state. (Measured before the pose-composition fix in `src/vo.py`; re-measured on the PNG frames: 1.69 m before vs 1.73 m after the fix. For VO vs VIO numbers see `output/VIO_REPORT.md`.)

### Citation

If you use EuRoC in academic work, cite the original dataset paper:

> M. Burri *et al.*, “The EuRoC micro aerial vehicle datasets,” *International Journal of Robotics Research (IJRR)*, 2016.

For the latest download links, documentation, and license terms, use the official ETH Research Collection page linked above.

---

## Tech Stack

| Layer | Technologies |
|-------|----------------|
| **Backend** | Python, FastAPI, OpenCV, NumPy, PyYAML |
| **Frontend** | Angular 21, TypeScript, Angular Material, Plotly.js |
| **Transport** | WebSocket (full-duplex frame streaming), REST (calibration, profiles, trajectory export/evaluation) |
| **Infrastructure** | Docker, Docker Compose, Nginx, Cloudflare Tunnel (optional) |

---

## Project Structure (high level)

```text
Coursework/
├── vo-uav/                 # FastAPI backend — VO, calibration, profiles
│   ├── src/vo.py           # Visual odometry engine
│   ├── src/trajectory_eval.py  # TUM export, Sim(3) scale, ATE vs EuRoC GT
│   ├── src/camera_calibration.py
│   ├── src/routers/stream.py
│   ├── src/routers/trajectory.py
│   └── storage/configs/    # Saved camera profiles (YAML)
├── scripts/
│   ├── make_video.py       # EuRoC frames → MP4
│   └── run_vo_eval.py      # Batch VO + GT evaluation
└── vo-frontend/            # Angular SPA — capture, calibrate, visualize
```

### Trajectory API

| Endpoint | Description |
|----------|-------------|
| `GET /api/trajectory/euroc-sequences` | List EuRoC sequences with GT availability |
| `POST /api/trajectory/export-tum` | Export trajectory as TUM text (raw or scaled) |
| `POST /api/trajectory/evaluate` | Sim(3) alignment, global scale **s**, ATE, scaled TUM |

See interactive docs at http://localhost:8000/docs.

---

## References and related work

The VO pipeline draws on well-established ideas from monocular SLAM/VO literature:

- **PTAM** — separate tracking with keyframe-based structure  
- **ORB-SLAM** — robust feature management, relocalization, and map-centric design (this project implements a simplified real-time subset)  
- **OpenCV calibration tutorial** — chessboard-based pinhole camera calibration  

For production-grade accuracy, systems typically add bundle adjustment, loop closure, and/or IMU fusion. This project prioritizes a **real-time, browser-accessible demo** with explicit camera calibration support.
