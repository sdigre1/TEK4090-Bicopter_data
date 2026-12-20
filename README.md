# BiCopter (TEK4090)

Data, models and MATLAB code for the TEK4090 final assignment: a 1-DOF bicopter
arm with an Arduino Nano 33 IoT, plus simulations.

Research question: under jammed angle measurements, how long can an MPC or LQG
controller with a Kalman predictor keep the closed loop stable and within
constraints, and does that holdover time depend on the quality of the
identified model?

## Structure

One folder per step of the project plan. Status as of 20 Dec 2026. Run order: [`TUTORIAL_how_to_run_the_github_repo.md`](TUTORIAL_how_to_run_the_github_repo.md).

| Step | Folder | Contents | Status |
|---|---|---|---|
| 0 Collect I/O data | [`00_Collect_IO_data/`](00_Collect_IO_data/) | Raw open-loop rig runs (ID and VAL), plotting script, run log | Done |
| 1 System identification (ARX) | [`01_ARX_identification/`](01_ARX_identification/) | `Run_Bicopter_ARX_Models.mlx`: rig runs, ARX1, ARX2/ARX3, export to state space. Writes the models here (see below) | Done |
| 2 Models of different quality, ARX to state space | [`02_ARX_quality_models/`](02_ARX_quality_models/) | `Compare_ARX_Models.m` and its figures. The models are in `01_ARX_identification/`; the state-space export is `export_arx` in the step 1 script | Done |
| 3 Parameter estimation | [`03_Parameter_estimation/`](03_Parameter_estimation/) | `Estimate_noise_and_uncertainty.m`: noise levels from the rig data, Kalman filter Q and R, parameter uncertainty of ARX1-ARX3 | Done |
| 4 Kalman filter | [`04_Kalman_Filter/`](04_Kalman_Filter/) | `Kalman_Filter_Predictor.m`, `Test_Kalman_Filter.m` (the filters without jamming), `tune_kalman_filter.m` and results. Noise from step 3 (`noise_settings.m`). Current tuning summary in `results/KF/` | Done |
| 5 LQG controller | [`05_LQG_Controller/`](05_LQG_Controller/) | `create_lqg.m`, `tune_lqr.m`. Current tuning summary in `results/LQR/` (R = 3e-4) | Done |
| 6 MPC | [`06_MPC_Controller/`](06_MPC_Controller/) | `create_mpc.m`, `tune_mpc.m`, `refine_mpc_tuning.m`. Current tuning summary in `results/MPC/` (rate weight 0.3). `test_mpc*.m` and `results/MPC_tuning/` are from the old noise | Done |
| 7 Closed loop without attacks | [`07_CL_validation_no_jamming/`](07_CL_validation_no_jamming/) | `simulate_closed_loop.m`, `validate_closed_loop.m`, `run_comparison.m`, `reference_path.m`, nominal results (±5 deg steps, 20 Dec) | Done |
| 8 Jamming | [`08_Jamming/`](08_Jamming/) | `jamming_mask.m` (used by every script that jams), `Test_Kalman_Filter_Jam.m` (open-loop filter test in a jam). `run_jamming_comparison.m` (closed loop, jam from 5 s, results in `10_Holdover_time_uncertainty/results/`) | Done (simulation) |
| 8.5 Jamming on the rig | [`08.5_Jamming_Hardware/`](08.5_Jamming_Hardware/) | LQG with the angle jammed on the rig: `make_hw_lqg.m`, `Bicopter_LQG_jam.slx` (edited copy of `Bicopter_ClosedLoop_SS.slx`), `run_hw_lqg_test.m` | Ready, not tested on the rig |
| 8.5 bonus: MPC on the rig | [`08.5_Jamming_Hardware_MPC_as_bonus/`](08.5_Jamming_Hardware_MPC_as_bonus/) | MPC and Kalman filter on the PC over WiFi, board holds u: `Bicopter_MPC_pc.slx` (edited copy of `Bicopter_ClosedLoop_SS.slx`), `run_hw_mpc_test.m` | Ready, not tested on the rig |
| 9 Model-based holdover and baseline estimator | [`09_Holdover_and_baseline/`](09_Holdover_and_baseline/) | `run_baseline_comparison.m`: Kalman predictor against a hold-last-measurement baseline (`simulate_closed_loop(..., "hold")`) | Done (simulation) |
| 10 Holdover time, model uncertainty | [`10_Holdover_time_uncertainty/`](10_Holdover_time_uncertainty/) | `calculate_holdover_time.m`, `calculate_drift_holdover.m`, `run_ladder_holdover.m` (holdover over the 51-model ladder), jamming results | In progress |

The identified models live in step 1's folder,
[`01_ARX_identification/`](01_ARX_identification/): `ARX1.mat`-`ARX3.mat`
(state space `A, B, C, D, Ts`), `ARX2_ensemble.mat`, `ARX3_ensemble.mat`,
`ARX_quality_summary.csv`, and earlier exports in `old/`. Written by the step 1
live script, read by steps 2 and 4-10. ARX1 is also the simulated true plant.
(They used to be in `Identified_Models/`, which is no longer used.)

Shared, at the root: [`setup_paths.m`](setup_paths.m) puts the step folders on
the MATLAB path. It finds them by their number (`00_` to `10_`), so a renamed or
new step folder needs no change there.

## Running the MATLAB code

- Any current folder works. Simplest: make the repo root MATLAB's current
  folder, type `setup_paths` once, then open any script and press Run.
  Each script finds the repo itself (local function `repo_root` at the end
  of the script) and starts with `addpath(repo_root()); root = setup_paths();`.
- Do not use `addpath(genpath(...))`
  on the repo: the tuning scripts keep snapshot copies of `create_mpc.m` and
  `Kalman_Filter_Predictor.m` in their run folders, and those would shadow the
  real functions.
- Tuning scripts write each run to `<step>/results/<name>/run_<timestamp>/`.
  Git ignores these run folders; copy the summaries worth keeping one level up,
  into `<step>/results/<name>/`.
- Toolboxes: System Identification, Control System, Model Predictive Control.
- `Bicopter_OpenLoop.slx` (the deployed rig model, not in this repo) is read
  only: never modify it.

## Adding data

- Keep raw measurements unchanged after committing them. Save processed data
  separately and describe how it was produced.
- Use names that sort well, such as `openloop_ID_20261218_193336.csv`.
- Record the date, setup, sample time, parameters and anything unusual in the
  step folder's README.
- Ask before committing files near GitHub's 50 MB warning or 100 MB hard limit;
  Git LFS may be appropriate.

## Working with the repository

First time only, clone the repository:

```bash
git clone https://github.com/sdigre1/TEK4090-Bicopter_data.git
```

Before working, fetch teammates' changes:

```bash
git pull
```

To share changes:

```bash
git add <files or folder>
git commit -m "Describe the experiment or analysis"
git push
```

If a push is rejected because someone else pushed first, run `git pull` and
then try `git push` again. Move or rename files with `git mv` and agree on it
with the team first, so a merge does not bring old copies back.
