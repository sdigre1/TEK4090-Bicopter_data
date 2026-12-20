# How to run the repo

Which scripts to run, in which order, to go from the rig data to the jamming
results. Status 20 Dec 2026.

## Before you start

- MATLAB with System Identification, Control System, Model Predictive Control
  and Simulink. For the rig (step 0 and 8.5) also the Simulink Support Package
  for Arduino Hardware.
- Windows: run `git config core.longpaths true` once, the repo paths are long.
- Open MATLAB, make the repo root (`TEK4090-Bicopter_data`) the current folder,
  open a script and press **Run**. Every script finds the repo and sets the
  path itself (`setup_paths.m`), so you never need to add folders by hand.
- Close a live script (`.mlx`) without saving if you did not mean to change
  it: saving an open `.mlx` overwrites edits made on disk.
- Close any CSV files that are open in VS Code before a rerun. An open tab can
  write old values back over new results.
- Never modify `Bicopter_OpenLoop.slx`.

## Run order

Each step reads what the steps before it wrote, so run them in this order.
Steps 1-3 only need rerunning if the rig data changes. Times are from a
normal laptop.

| Step | Run | What it does / writes |
|---|---|---|
| 0 | `00_Collect_IO_data/Collect_IO_data.m` | **Only for new rig data.** One rig run per press: set `run_part` to `"spin"`, then `"id"`, then `"val"`. Saves `openloop_*.csv/.mat`. The current runs (19 Dec, +-15 PWM, zero level 90) are already in the folder, so skip this. `PING_test.m` checks the WiFi link. |
| 1 | `01_ARX_identification/Run_Bicopter_ARX_Models.mlx` | Identifies ARX1 (best), ARX2 and ARX3 (worse) from the ID run, scores them on the VAL run. Writes `ARX1.mat`-`ARX3.mat`, ensembles, `ARX_ladder.mat` and summaries in the same folder. |
| 2 | `02_ARX_quality_models/Compare_ARX_Models.m` | Poles, zeros, step and Bode plots of ARX1-3 (paper figures). |
| 3 | `03_Parameter_estimation/Estimate_noise_and_uncertainty.m` | Noise levels from the rig data and model uncertainty. Writes `noise_parameters.mat`, which `noise_settings.m` gives to every later step. |
| 4 | `04_Kalman_Filter/Test_Kalman_Filter.m` | Checks the three Kalman filters without jamming (honest / pessimistic). |
| 4 | `04_Kalman_Filter/tune_kalman_filter.m` | Sensitivity check only, changes nothing downstream (the filters use the measured noise, decided 19 Dec). |
| 5 | `05_LQG_Controller/tune_lqr.m` | Sweeps the LQR weight. If it picks a different R than the one in `create_lqg.m` (now 3e-4), put the new value there. |
| 6 | `06_MPC_Controller/tune_mpc.m` | Sweeps the MPC input-rate weight. If it picks a different value than in `create_mpc.m` (now 0.3), put it there. `refine_mpc_tuning.m` is optional; `test_mpc.m` and `test_mpc_kalman.m` still use the old noise, skip them. |
| 7 | `07_CL_validation_no_jamming/run_comparison.m` | MPC and LQG with ARX1-3, 30 seeds, no jamming (about 15 min). Writes `results/nominal_comparison*`. Should show no angle or input violations. |
| 8 | `08_Jamming/Test_Kalman_Filter_Jam.m` | Open-loop filter test in a jam: how fast each filter's prediction error grows. |
| 8 | `08_Jamming/run_jamming_comparison.m` | Same runs as step 7 with the angle jammed from 5 s, plus an unjammed twin per run (about 20 min). Prints the constraint holdover and the drift holdover. Writes `10_Holdover_time_uncertainty/results/jamming_comparison*`. |
| 8 | `08_Jamming/plot_paths.m` | Optional figure: reference path and true angle for ARX1-3, LQG and MPC, jammed and unjammed, for one seed (about 1 min). Saves `08_Jamming/figures/paths_seed301.png`. |
| 8.5 | `08.5_Jamming_Hardware/` | LQG jamming test on the rig. Follow `08.5_Jamming_Hardware/README.md`: `make_hw_lqg.m`, build and deploy `Bicopter_LQG_jam.slx`, then `run_hw_jam_test.m`. Not yet tested on the rig. |
| 8.5 bonus | `08.5_Jamming_Hardware_MPC_as_bonus/` | MPC jamming test on the rig, with the MPC solved on the PC over WiFi. Follow its README: build and deploy `Bicopter_MPC_pc.slx` once, then `run_hw_mpc_test.m` per model. Not yet tested on the rig. |
| 9 | `09_Holdover_and_baseline/run_baseline_comparison.m` | Kalman predictor against the hold-last-measurement baseline, both jammed (about 25 min). Writes `09_Holdover_and_baseline/results/baseline_comparison*`. |
| 10 | `10_Holdover_time_uncertainty/run_ladder_holdover.m` | Runs all 51 models of the quality ladder jammed and unjammed (LQG, about 2 min; MPC optional and slow). Estimation error, drift and constraint failures against model fit and gain error. Writes `results/ladder_holdover*`. Not yet run. The folder also holds the holdover functions used by steps 8-10. |

## Where the shared settings live

- Noise (simulation and Kalman filters): `03_Parameter_estimation/noise_settings.m`
  (`noise_settings()` for simulation, `noise_settings("rig")` on the rig).
- Reference path (random +-5 deg steps, one at the jam start):
  `07_CL_validation_no_jamming/reference_path.m`.
- Closed-loop simulation used by steps 7-9:
  `07_CL_validation_no_jamming/simulate_closed_loop.m`.
- Controller weights: `05_LQG_Controller/create_lqg.m` (R) and
  `06_MPC_Controller/create_mpc.m` (rate weight).

## Files that are not on GitHub

`*_full.mat` (all simulations of a comparison run, over 100 MB) are left out by
`.gitignore`. Rerun step 7 or 8 to get them back.

Discussion points for the paper are collected in
`Things_to_discuss_in_the_paper.md`.
