# light_slam

Lightweight hybrid visual-inertial SLAM for indoor robots that revisit the same space for long periods (target: robot vacuum, later an embedded vector DSP). Plan: [docs/dev_plan.md](docs/dev_plan.md), backlog: [docs/TODO.md](docs/TODO.md), milestone reports: [reports/](reports/), datasets: [docs/datasets.md](docs/datasets.md).

**Hand-off guide (status, rules, environment, code map, experiment procedure): [docs/handoff.md](docs/handoff.md).** Status 2026-12-14: M0–M7 done (latest: [reports/M7.md](reports/M7.md) 8.13). Official presets `config/m7_{euroc,robot,robot_wheel}.cfg`; all options: [docs/options.md](docs/options.md).

## Layout

| path | content |
|---|---|
| `slam/` | library: config, dataset loader (EuRoC / OpenLORIS / CID-SIMS in ASL layout), run outputs; monocular SLAM (GFTT/ORB features, KLT bridge, map, matcher, Ceres covisibility local BA with divergence guard, tracking / local mapping); IMU preintegration, visual-inertial alignment, IMU factors in the local BA (M3); MIH loop closure, 4-DoF PnP, pose graph (M4); map save/load, wheel odometry (M5); health gate, submaps (M6); own kernels in `slam/kernel/` replacing the OpenCV/Ceres hot path (M7). File-by-file table: docs/handoff.md 5 |
| `apps/run_seq.cpp` | deterministic offline runner (one sequence, one run directory); `apps/vi_init_eval.cpp` offline alignment evaluation |
| `config/` | official presets `m7_euroc.cfg` (drone), `m7_robot.cfg` / `m7_robot_wheel.cfg` (ground robot, without / with wheel odometry); `m2_gftt.cfg` … `m6_*.cfg` stay for the include chain and past baselines |
| `tests/` | unit checks (`ctest`) |
| `tools/eval.py` | ATE / RPE 1·5·10 m / revisit / resets / coverage / timing per run directory |
| `tools/summarize.py` | comparison tables vs a reference run (markdown) |
| `tools/perturb_summary.py` | perturbation-set summary (resets, collapses) |
| `tools/` (others) | diagnosis and offline analysis: IMU (`imu_check`, `imu_noise_k`, `td_check`), VI checks (`vi_summary`, `vi_check_gt`, `vi_check_run`), scale (`scale_track`, `depth_check`), features (`feat_overlap`, `desc_match`), loops (`loop_check`, `revisit_recall`), M6/M7 summaries (`m6_summary`, `m7_profile`), `zupt_check`, `seq_stats`, `still_sharpness`, `seg_summary`, `check_m0`, `orb_final_to_tum`, CID-SIMS converter |
| `scripts/` | `run_set.sh` (sequence sets, stability set), `lib.sh` (sequence lists), `run_seg.sh` (init segments), `run_m6_scenarios.sh` (blackout / kidnap), `import_baselines.sh`, `m0.sh`, `run_orbslam3_mono.sh` (ORB-SLAM3 monocular baseline) |
| `docker/run.sh` | build/eval container (image `vio-ros2:humble` from vio_test) |
| `results/M<n>/` | committed evaluation CSVs and tables; raw runs in `results/runs/` are not committed |

## Build and run

Everything runs in the container (OpenCV 4.5, Eigen 3.4, Ceres 2.2, Python + numpy):

```bash
docker/run.sh "cmake -S . -B build -G Ninja && cmake --build build && ./build/tests/test_m0"
```

```bash
docker/run.sh scripts/run_set.sh my_run --seqs euroc -j 4 -- --config /light_slam/config/m7_euroc.cfg
```

```bash
docker/run.sh python3 tools/eval.py --root results/runs --names my_run --csv results/my_run.csv
```

The whole M0 harness (build, tests, baselines, self-checks, tables in `results/M0/`):

```bash
scripts/m0.sh
```

Datasets are read from `$LS_DATA` (default `~/Workspace/vio_data`, mounted read-only at `/data`). EuRoC uses the OpenVINS re-estimated GT `gt_openvins.csv`.
