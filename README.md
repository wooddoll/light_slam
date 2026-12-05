# light_slam

Lightweight hybrid visual-inertial SLAM for indoor robots that revisit the same space for long periods (target: robot vacuum, later an embedded vector DSP). Plan: [dev_plan.md](dev_plan.md), backlog: [TODO.md](TODO.md), milestone reports: [reports/](reports/).

## Layout

| path | content |
|---|---|
| `slam/` | library: config, dataset loader (EuRoC / OpenLORIS in ASL layout), run outputs; M1 monocular ORB SLAM (ORB features, map, matcher, Ceres covisibility local BA with divergence guard, tracking / local mapping) |
| `apps/run_seq.cpp` | deterministic offline runner (one sequence, one run directory) |
| `tests/` | unit checks (`ctest`) |
| `tools/eval.py` | ATE / RPE 1·5·10 m / revisit / resets / coverage / timing per run directory |
| `tools/summarize.py` | comparison tables vs a reference run (markdown) |
| `tools/scale_track.py` | local scale over time windows (monocular diagnosis) |
| `scripts/` | `run_set.sh` (sequence sets, stability set), `import_baselines.sh`, `m0.sh`, `run_orbslam3_mono.sh` (ORB-SLAM3 monocular baseline) |
| `docker/run.sh` | build/eval container (image `vio-ros2:humble` from vio_test) |
| `results/M<n>/` | committed evaluation CSVs and tables; raw runs in `results/runs/` are not committed |

## Build and run

Everything runs in the container (OpenCV 4.5, Eigen 3.4, Ceres 2.2, Python + numpy):

```bash
docker/run.sh "cmake -S . -B build -G Ninja && cmake --build build && ./build/tests/test_m0"
```

```bash
docker/run.sh scripts/run_set.sh my_config -- --set run.mode=gt
```

```bash
docker/run.sh python3 tools/eval.py --root results/runs --names my_config --csv results/my_config.csv
```

The whole M0 harness (build, tests, baselines, self-checks, tables in `results/M0/`):

```bash
scripts/m0.sh
```

Datasets are read from `$LS_DATA` (default `~/Workspace/vio_data`, mounted read-only at `/data`). EuRoC uses the OpenVINS re-estimated GT `gt_openvins.csv`.
