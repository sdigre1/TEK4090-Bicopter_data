# BiCopter (TEK4090)

Data, models and MATLAB code for the TEK4090 final assignment: a 1-DOF bicopter
arm with an Arduino Nano 33 IoT, plus simulations.

Research question: under jammed angle measurements, how long can an MPC or LQG
controller with a Kalman predictor keep the closed loop stable and within
constraints, and does that holdover time depend on the quality of the
identified model?

## Structure

One folder per step of the project plan. Status as of 19 Dec 2026.

| Step | Folder | Contents | Status |
|---|---|---|---|
| 0 Collect I/O data | [`0_Collect_IO_data/`](0_Collect_IO_data/) | Raw open-loop rig runs (ID and VAL), plotting script, run log | Done |
| 1 System identification (ARX) | [`1_ARX_identification/`](1_ARX_identification/) | `Run_Bicopter_ARX_Models.mlx`: rig runs, ARX1, ARX2/ARX3, export to state space. Writes the models here (see below) | Done |
| 2 Models of different quality, ARX to state space | [`2_ARX_quality_models/`](2_ARX_quality_models/) | `Compare_ARX_Models.m` and its figures. The models are in `1_ARX_identification/`; the state-space export is `export_arx` in the step 1 script | Done |
| 3 Parameter estimation | [`3_Parameter_estimation/`](3_Parameter_estimation/) | `Estimate_noise_and_uncertainty.m`: noise levels from the rig data, Kalman filter Q and R, parameter uncertainty of ARX1-ARX3 | In progress |
| 4 Kalman filter, LQG | [`4_Kalman_Filter_LQG/`](4_Kalman_Filter_LQG/) | `Kalman_Filter_Predictor.m`, `create_lqg.m`, `Test_Kalman_Filter.m` (the filters without jamming), tuning scripts and results. Noise from step 3 (`noise_settings.m`) | In progress (rerun with the rig noise) |
| 5 MPC | [`5_MPC_Controller/`](5_MPC_Controller/) | `create_mpc.m`, test and tuning scripts, tuning results | Done (simulation) |
| 6 Closed loop without attacks | [`6_CL_validation_no_jamming/`](6_CL_validation_no_jamming/) | `simulate_closed_loop.m`, `validate_closed_loop.m`, `run_comparison.m`, nominal results | Done (simulation) |
| 7 Jamming | [`7_Jamming/`](7_Jamming/) | `jamming_mask.m` (used by every script that jams), `Test_Kalman_Filter_Jam.m` (open-loop filter test in a jam). Closed-loop jamming runs in `simulate_closed_loop.m` | Partial |
| 8 Holdover and baseline estimator | [`8_Holdover_and_baseline/`](8_Holdover_and_baseline/) | README: the baseline estimator is missing | Partial |
| 9 Holdover time, model uncertainty | [`9_Holdover_time_uncertainty/`](9_Holdover_time_uncertainty/) | `calculate_holdover_time.m`, jamming results | Partial |

The identified models live in step 1's folder,
[`1_ARX_identification/`](1_ARX_identification/): `ARX1.mat`-`ARX3.mat`
(state space `A, B, C, D, Ts`), `ARX2_ensemble.mat`, `ARX3_ensemble.mat`,
`ARX_quality_summary.csv`, and earlier exports in `old/`. Written by the step 1
live script, read by steps 2 and 4-9. ARX1 is also the simulated true plant.
(They used to be in `Identified_Models/`, which is no longer used.)

Shared, at the root: [`setup_paths.m`](setup_paths.m) puts the step folders on
the MATLAB path.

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
