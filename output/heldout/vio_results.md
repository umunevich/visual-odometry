# VO без IMU vs VIO на EuRoC MAV

Згенеровано `scripts/run_vio_eval.py` 2026-12-13 13:59 UTC (vo-uav `f6e73b4`, repo `043ae6d`).

Траєкторії камери cam0 (еталон = поза тіла з `state_groundtruth_estimate0` × `T_BS` камери). Еталон використано **лише для метрик**; ні ініціалізація, ні фільтр його не бачать.

* **Sim(3)** — масштаб підганяється до еталону (оракул; у реальному польоті недоступний).
* **SE(3)** — лише поворот і зсув; масштаб має бути метричним сам по собі.
* Рядки VO та VIO порівнюються на **спільних кадрах** (де VO відстежує і VIO вже ініціалізовано). «VIO, усі кадри» — всі кадри після ініціалізації VIO, включно з тими, де VO втратив трекінг.
* Похибка масштабу = 100·(1/s − 1), s — оптимальний Sim(3)-масштаб оцінка→еталон («+» — траєкторія завелика). Дрейф = середнє RPE(10 м)/10 м.
* Швидкодія без декодування PNG; VIO = фронтенд VO + EKF. Машина: arm64 / Darwin 27.2.0 / Python 3.14.6.
* **V1_01_easy** — послідовність, на якій підбирались гіперпараметри (позначено †). Інші послідовності — без підлаштування.

| Послідовність | Метод | Вирівнювання | ATE RMSE, м | RPE 1 м, м | RPE 10 м, м | Похибка масштабу, % | Дрейф, % відстані | Покриття кадрів, % | Кадр/с | мс/кадр |
|---|---|---|---|---|---|---|---|---|---|---|
| MH_04_difficult | VO без IMU | Sim(3) — масштаб з еталону (оракул) | 4.615 | 0.970 | 6.240 | — | 51.3 | 93.2 | 222.0 | 4.5 |
| MH_04_difficult | VO без IMU | SE(3), без масштабу | 111.612 | 0.873 | 8.543 | 2147.1 | 83.7 | 93.2 | 222.0 | 4.5 |
| MH_04_difficult | VIO (ESKF) | SE(3), без масштабу | 6.414 | 0.515 | 4.749 | 81.4 | 25.1 | 93.2 | 170.6 | 5.9 |
| MH_04_difficult | VIO (ESKF), усі кадри | SE(3), без масштабу | 6.391 | 0.546 | 4.888 | 81.3 | 26.1 | 94.1 | 170.6 | 5.9 |
| MH_04_difficult | Legacy VO (виправлений) | Sim(3) — оракул | 4.568 | — | — | — | — | 100.0 | 89.8 | 11.1 |
| MH_04_difficult | Legacy VO (до виправлення) | Sim(3) — оракул | 5.342 | — | — | — | — | 100.0 | 90.6 | 11.0 |
| MH_05_difficult | VO без IMU | Sim(3) — масштаб з еталону (оракул) | 3.312 | 1.160 | 5.423 | — | 43.6 | 81.1 | 238.4 | 4.2 |
| MH_05_difficult | VO без IMU | SE(3), без масштабу | 115.362 | 0.881 | 8.863 | 2233.1 | 87.8 | 81.1 | 238.4 | 4.2 |
| MH_05_difficult | VIO (ESKF) | SE(3), без масштабу | 0.605 | 0.181 | 1.093 | 0.2 | 8.7 | 81.1 | 201.0 | 5.0 |
| MH_05_difficult | VIO (ESKF), усі кадри | SE(3), без масштабу | 0.666 | 0.197 | 1.218 | -0.1 | 9.8 | 92.7 | 201.0 | 5.0 |
| MH_05_difficult | Legacy VO (виправлений) | Sim(3) — оракул | 4.729 | — | — | — | — | 100.0 | 86.8 | 11.5 |
| MH_05_difficult | Legacy VO (до виправлення) | Sim(3) — оракул | 5.192 | — | — | — | — | 100.0 | 86.3 | 11.6 |
| V1_03_difficult | VO без IMU | Sim(3) — масштаб з еталону (оракул) | 1.405 | 1.218 | 2.228 | — | 20.8 | 43.8 | 216.6 | 4.6 |
| V1_03_difficult | VO без IMU | SE(3), без масштабу | 11.802 | 0.796 | 6.364 | 1753.2 | 59.6 | 43.8 | 216.6 | 4.6 |
| V1_03_difficult | VIO (ESKF) | SE(3), без масштабу | 0.696 | 0.216 | 0.640 | -0.4 | 6.0 | 43.8 | 188.7 | 5.3 |
| V1_03_difficult | VIO (ESKF), усі кадри | SE(3), без масштабу | 0.695 | 0.217 | 0.615 | 7.8 | 5.7 | 73.5 | 188.7 | 5.3 |
| V1_03_difficult | Legacy VO (виправлений) | Sim(3) — оракул | 1.519 | — | — | — | — | 100.0 | 133.3 | 7.5 |
| V1_03_difficult | Legacy VO (до виправлення) | Sim(3) — оракул | 1.454 | — | — | — | — | 100.0 | 132.0 | 7.6 |
| V2_01_easy | VO без IMU | Sim(3) — масштаб з еталону (оракул) | 0.579 | 0.191 | 0.772 | — | 7.1 | 92.1 | 237.3 | 4.2 |
| V2_01_easy | VO без IMU | SE(3), без масштабу | 5.034 | 0.590 | 4.108 | 216.5 | 37.0 | 92.1 | 237.3 | 4.2 |
| V2_01_easy | VIO (ESKF) | SE(3), без масштабу | 0.180 | 0.098 | 0.264 | -0.6 | 2.4 | 92.1 | 199.8 | 5.0 |
| V2_01_easy | VIO (ESKF), усі кадри | SE(3), без масштабу | 0.181 | 0.098 | 0.264 | -0.6 | 2.4 | 92.3 | 199.8 | 5.0 |
| V2_01_easy | Legacy VO (виправлений) | Sim(3) — оракул | 1.936 | — | — | — | — | 100.0 | 96.5 | 10.4 |
| V2_01_easy | Legacy VO (до виправлення) | Sim(3) — оракул | 1.930 | — | — | — | — | 100.0 | 96.8 | 10.3 |
| V2_02_medium | VO без IMU | Sim(3) — масштаб з еталону (оракул) | 1.769 | 1.020 | 1.897 | — | 17.3 | 88.3 | 208.6 | 4.8 |
| V2_02_medium | VO без IMU | SE(3), без масштабу | 8.295 | 0.642 | 4.898 | 633.6 | 44.8 | 88.3 | 208.6 | 4.8 |
| V2_02_medium | VIO (ESKF) | SE(3), без масштабу | 0.352 | 0.120 | 0.358 | 5.6 | 3.2 | 88.3 | 171.6 | 5.8 |
| V2_02_medium | VIO (ESKF), усі кадри | SE(3), без масштабу | 0.354 | 0.123 | 0.357 | 5.6 | 3.2 | 94.0 | 171.6 | 5.8 |
| V2_02_medium | Legacy VO (виправлений) | Sim(3) — оракул | 1.991 | — | — | — | — | 100.0 | 103.1 | 9.7 |
| V2_02_medium | Legacy VO (до виправлення) | Sim(3) — оракул | 2.000 | — | — | — | — | 100.0 | 103.0 | 9.7 |
| V2_03_difficult | VO без IMU | Sim(3) — масштаб з еталону (оракул) | 1.869 | 2.379 | 4.155 | — | 40.1 | 51.8 | 137.6 | 7.3 |
| V2_03_difficult | VO без IMU | SE(3), без масштабу | 2.450 | 1.776 | 2.844 | 148.5 | 26.3 | 51.8 | 137.6 | 7.3 |
| V2_03_difficult | VIO (ESKF) | SE(3), без масштабу | 3.740 | 0.569 | 3.759 | 226.3 | 25.1 | 51.8 | 123.7 | 8.1 |
| V2_03_difficult | VIO (ESKF), усі кадри | SE(3), без масштабу | 4.516 | 0.694 | 3.878 | 331.9 | 26.9 | 90.4 | 123.7 | 8.1 |
| V2_03_difficult | Legacy VO (виправлений) | Sim(3) — оракул | 1.890 | — | — | — | — | 100.0 | 129.6 | 7.7 |
| V2_03_difficult | Legacy VO (до виправлення) | Sim(3) — оракул | 1.925 | — | — | — | — | 100.0 | 128.3 | 7.8 |

## Діагностика запусків

* **MH_04_difficult**: frames=2033, stopped=False, vo_ok_frames=1975, vo_sessions=2, vo_ms_per_frame=4.504, ekf_ms_per_frame=1.357, vio_initialized=True, vio_init_time_s=6.750, vio_updates=550, vio_rejected=75, vio_session_switches=1, vio_realignments=1, vio_final_scale=0.045
* **MH_05_difficult**: frames=2273, stopped=False, vo_ok_frames=1927, vo_sessions=3, vo_ms_per_frame=4.194, ekf_ms_per_frame=0.781, vio_initialized=True, vio_init_time_s=9.000, vio_updates=607, vio_rejected=1, vio_session_switches=1, vio_realignments=0, vio_final_scale=0.035
* **V1_03_difficult**: frames=2149, stopped=False, vo_ok_frames=1297, vo_sessions=43, vo_ms_per_frame=4.618, ekf_ms_per_frame=0.681, vio_initialized=True, vio_init_time_s=29.250, vio_updates=252, vio_rejected=18, vio_session_switches=35, vio_realignments=0, vio_final_scale=0.071
* **V2_01_easy**: frames=2280, stopped=False, vo_ok_frames=2163, vo_sessions=2, vo_ms_per_frame=4.214, ekf_ms_per_frame=0.791, vio_initialized=True, vio_init_time_s=9.500, vio_updates=684, vio_rejected=4, vio_session_switches=1, vio_realignments=0, vio_final_scale=0.524
* **V2_02_medium**: frames=2348, stopped=False, vo_ok_frames=2134, vo_sessions=11, vo_ms_per_frame=4.795, ekf_ms_per_frame=1.034, vio_initialized=True, vio_init_time_s=7.750, vio_updates=650, vio_rejected=16, vio_session_switches=10, vio_realignments=0, vio_final_scale=0.603
* **V2_03_difficult**: frames=1922, stopped=False, vo_ok_frames=1056, vo_sessions=38, vo_ms_per_frame=7.269, ekf_ms_per_frame=0.816, vio_initialized=True, vio_init_time_s=10.000, vio_updates=217, vio_rejected=84, vio_session_switches=36, vio_realignments=1, vio_final_scale=34.550
