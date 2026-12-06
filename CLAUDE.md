# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

TAG-K (ICRA 2026, arXiv 2510.04839): **Tail-Averaged Greedy Kaczmarz** for online inertial-parameter
estimation. Each estimator update solves a stacked linear system `A theta = b` (window of 6-row
Newton-Euler regressor snapshots, 10 inertial parameters: mass, CoM, inertia tensor). TAG-K = greedy
residual-driven row selection (GRK) + Polyak tail averaging; compared against RLS (forgetting
factor), KF (parameters-as-state) and other Kaczmarz variants in a closed-loop Crazyflie 2.1
quadrotor simulation with payload attach/detach and sensor noise. Pure CPU; no learning.

## Layout / architecture

- `online_estimators/` — installable package (hatchling, `pyproject.toml`, Python >= 3.10; deps numpy, scipy, autograd, matplotlib).
  - `estimators/` — every class implements `iterate(A, b) -> x` (`base.py` ABC). `rls.py`, `kf.py`, `rk.py` (RK, TARK, RK_* variants), `grk.py` (GRK, **TAGK**, *_Tikh), `block.py` (FDBK, IGRK, MGRK, REK).
  - `estimators/_backend.py` — if the C++ extension `online_estimation._core` imports, RLS/KF/RK/TARK/GRK/TAGK delegate to it (`HAS_CPP`); otherwise pure-Python fallback.
  - `dynamics/quadrotor.py` (13-state quaternion model, RK4, autograd Jacobians), `dynamics/double_pendulum.py`, `control/lqr.py`, `noise/models.py`, `trajectories/generators.py`.
  - `simulation/trial.py` — `make_estimator(name, ...)` registry (`tagk`, `rls_0.8`, `kf_low`, `gt`, ...) and `run_single_trial(...)` (closed loop, payload event, gated parameter updates; returns error time-series and A/b snapshots).
- `cpp/` — C++17 + Eigen + pybind11 implementations (scikit-build-core; `pip install ./cpp` -> module `online_estimation._core`).
- `python/` — original research scripts for the paper experiments (`exp_1..3`, `run_payload_trials_parallel.py`; 100 trials each, multi-process, write `.npz`), kept for reference; `python/common/estimation_methods.py` is the original implementation used by `tests/test_equivalence.py`.
- `tests/` — pytest (128 tests: dynamics, estimators, equivalence with old code, LQR, noise, trajectories, trial).
- `examples/` — `basic_estimation.py`, `compare_kaczmarz.py`, `quadrotor_trial.py`, `drifting_parameters.py`.

## Commands

```bash
pip install -e ".[dev]"      # package + pytest/ruff
pip install ./cpp            # optional C++ backend (needs cmake, Eigen3, C++17)
pytest                       # full suite
python examples/compare_kaczmarz.py
python examples/quadrotor_trial.py
```

## Docker (replication)

- `Dockerfile` (python:3.12-slim-bookworm + build-essential/cmake/libeigen3-dev) installs the package and builds the C++ backend (build asserts `HAS_CPP`).
- `docker/run_demo.sh` (default CMD): pytest suite, two examples, then `docker/mini_exp1.py` — a small version of the paper's Exp. 1 (figure-8, payload event, medium noise; estimators gt/tagk/rls/kf/rk/grk/tark over `DEMO_SEEDS` seeds), printing a table of failures, tracking error, parameter error and µs/update, and `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/a2r-lab__tag-k:demo .
docker run --rm --name osrr_tagk osrr/a2r-lab__tag-k:demo
docker run --rm --name osrr_tagk -e DEMO_SEEDS=10 -e DEMO_NOISE=high osrr/a2r-lab__tag-k:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/a2r-lab__tag-k:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/a2r-lab__tag-k:demo osrr/a2r-lab__tag-k:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
