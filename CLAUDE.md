# CLAUDE.md

## What this is

Code for T. Kim, B. Yoon, D. J. Lee, "UWB-Based Localization System Considering
Antenna Anisotropy and NLOS/Multipath Conditions", IROS 2024. A UWB range
measurement model with directional bias (real spherical harmonics of the
line-of-sight angle at tag and anchor) and an asymmetric heavy-tailed noise
(Gaussian for early, Cauchy for delayed ranges), calibrated by maximum
likelihood, and used in:

1. measurement model calibration (models A: no bias, Gaussian; B: bias,
   Gaussian; C: bias, asymmetric noise) — Table I;
2. anchor self-calibration: COLMAP SfM + continuous-time B-spline
   visual-inertial-ranging batch optimisation (Ceres) — Table II;
3. filtering-based state estimation: IMU-propagated error-state Kalman filter
   with EKF, Huber or the proposed iterative update — Table III.

All example datasets are bundled in `example/` (text files plus images for
anchor self-calibration). No ROS, no GPU.

## Build (native)

Dependencies: Eigen 3.3+, Ceres >= 2.1 (uses `ceres::Manifold`), yaml-cpp,
glog/gflags, and the NLopt C++ header (`calibration.hpp` includes
`<nlopt.hpp>` although it is not used or linked). Python: numpy, scipy,
matplotlib, pyquaternion (and requests for `create_colmap_prj.py`).

```
./script/00-1_configure_c++_project.sh
./script/00-2_build_c++_project.sh
```

Binaries land in `c++/build/app/`. All apps take
`example/config/project_directories.yaml` (paths for Env. #1; Env. #2 lines are
commented out) and, for most, a model type `A|AH|B|BH|C`.

## Run

`script/01-*` model calibration, `script/02-*` anchor self-calibration
(needs COLMAP between 02-1 and 02-2), `script/03-*` Kalman filters. The filters
use the ground-truth anchor poses (`use_calibrated_anchor = false` in
`c++/app/filtering_state_estimation.cpp`) and print `Position RMSE`.

## Architecture

- `c++/libinroluwb/optimizer/` — Ceres problems: `calibration` (model
  calibration), `match`/`scale`/`batch`/`align` (anchor self-calibration),
  `functor/` cost functions, `math/harmonics` and `math/spline`.
- `c++/libinroluwb/filter/` — Kalman filter (`kalman_filter.cpp`), IMU
  integration helpers (`filter_math_utility.cpp`), Jacobians.
- `c++/libinroluwb/utils/` — text/COLMAP binary IO, parameters, directories.
- `c++/app/` — one executable per pipeline step.
- `python/` — COLMAP project creation, plotting (histograms, anchors,
  trajectories; all call `plt.show()`).

## Docker (replication)

- `Dockerfile` (Ubuntu 24.04): builds the C++ code with at most 3 jobs; the
  default command `docker/run_demo.py` calibrates models A/B/C, evaluates them
  on the test set (`docker/eval_model_test.py`, Table I) and runs the five
  filters on both environments (Table III, ground-truth anchors), printing
  `[demo] RESULT: PASS|FAIL`.
- `docker/fix_eigen_auto.sh` is applied to the copy of the sources in the
  image: Eigen expressions stored in `auto` variables dangle
  (`filter_math_utility.cpp` get_Sigmma1/2/3, `kalman_filter.cpp`
  get_measurement_jacobian); without it the GCC 13 Release build diverges.
- `docker/Dockerfile.anchor_calib` + `docker/run_anchor_calibration.py`:
  optional COLMAP-based anchor self-calibration (Table II), CPU only
  (Ubuntu COLMAP 3.9.1 package; slow).
- `docker/Dockerfile.anchor_calib_gpu`: the same stage with COLMAP 3.9.1
  built from source with CUDA (GPU SIFT extraction and matching; the mapper
  stays on CPU). It also builds `filtering_state_estimation_calibrated`, a
  build-time copy of `c++/app/filtering_state_estimation.cpp` with
  `use_calibrated_anchor = true`, for the "calibrated" columns of Table III.
  `STAGE=colmap` (needs `--gpus all`) and `STAGE=chain` (CPU) share `OUT_DIR`;
  usage is in the Dockerfile header.

```
docker build --progress=plain -t osrr/inrol__inrol_uwb_localization:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/inrol__inrol_uwb_localization:demo
```
