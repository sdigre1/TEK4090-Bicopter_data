# How to run the repo

Which scripts to run, in which order, to go from the rig data to the jamming
results and the paper's figures and tables. Status 20 Dec 2026 (evening):
steps 0-10 and the rig tests (8.5, 8.5 bonus) have all been run.

## Before you start

- MATLAB with System Identification, Control System, Model Predictive Control
  and Simulink. For the rig (step 0 and 8.5) also the Simulink Support Package
  for Arduino Hardware.
- Windows: run `git config core.longpaths true` once, the repo paths are long.
  Simulink builds from inside the repo also break the 260-character path limit,
  so the rig scripts build in `C:\sl_build` (see step 8.5).
- Open MATLAB, make the repo root (`TEK4090-Bicopter_data`) the current folder,
  open a script and press **Run**. Every script finds the repo and sets the
  path itself (`setup_paths.m`), so you never need to add folders by hand.
- Close a live script (`.mlx`) without saving if you did not mean to change
  it: saving an open `.mlx` overwrites edits made on disk.
- Close any CSV files that are open in VS Code before a rerun. An open tab can
  write old values back over new results.
- Never modify `Bicopter_OpenLoop.slx`.
- The rig models (`Bicopter_LQG_jam.slx`, `Bicopter_MPC_pc.slx`) contain the
  WiFi name and password of the hotspot they were built for.

## Run order

Each step reads what the steps before it wrote, so run them in this order.
Steps 1-3 only need rerunning if the rig data changes. Times are from a
normal laptop. Folders called `results/<name>/run_<yyMMdd_HHmmss>/` are raw
tuning runs and are not on GitHub; the summary of the run the paper uses is
copied next to them in `results/<name>/` with a `SOURCE.txt`.

| Step | Run | What it does / writes |
|---|---|---|
| 0 | `00_Collect_IO_data/Collect_IO_data.m` | **Only for new rig data.** One rig run per press: set `run_part` to `"spin"`, then `"id"`, then `"val"`. Saves `openloop_*.csv/.mat`. The current runs (19 Dec, +-15 PWM, zero level 90) are already in the folder, so skip this. `PING_test.m` checks the WiFi link, `Vizualising_openloopTest.m` plots a run. |
| 1 | `01_ARX_identification/Run_Bicopter_ARX_Models.mlx` | Identifies ARX1 (best), ARX2 and ARX3 (worse) from the ID run, scores them on the VAL run. Writes `ARX1.mat`-`ARX3.mat`, ensembles, `ARX_ladder.mat` (51 models), `ARX_quality_summary.csv` and `ARX_ladder_summary.csv` in the same folder. |
| 2 | `02_ARX_quality_models/Compare_ARX_Models.m` | Poles, zeros, step, Bode, validation, ladder and s-plane plots of ARX1-3. Writes `figures/ARX_*.pdf/.png`, `ARX_comparison_metrics.csv` (fit, DC ratio, dominant pole: Table I) and `ARX_ladder_levels.csv`. **Rerun once:** the figures in the repo are from 19 Dec 18:08, before the s-plane figure (`ARX_splane.*`) was added. |
| 2 | `02_ARX_quality_models/Compute_impulse_error.m` | Impulse-response error eta_g and DC ratio kappa of every model against ARX1 (paper eq. (8), Table I), seconds. Writes `figures/ARX_impulse_error.csv` (ARX1-3) and `figures/ARX_ladder_impulse_error.csv` (51 ladder models), and prints sum\|g_j\| and the DC gain of ARX1 in deg/PWM. |
| 3 | `03_Parameter_estimation/Estimate_noise_and_uncertainty.m` | Noise levels from the rig data and model uncertainty. Writes `noise_parameters.mat`, `ARX_samples.mat`, `step3_summary.csv`, `step3_kalman_check.csv` and `figures/`. `noise_settings.m` gives the noise to every later step. |
| 4 | `04_Kalman_Filter/Test_Kalman_Filter.m` | Checks the three Kalman filters without jamming (honest / pessimistic). Writes `kalman_test_summary.csv` and `figures/kalman_test`. |
| 4 | `04_Kalman_Filter/tune_kalman_filter.m` | Sensitivity check only, changes nothing downstream (the filters use the measured noise, decided 19 Dec). Writes `results/KF/run_<stamp>/`. |
| 5 | `05_LQG_Controller/tune_lqr.m` | Sweeps the LQR weight on the +-5 deg step reference. If it picks a different R than the one in `create_lqg.m` (now 3e-4), put the new value there. Writes `results/LQR/run_<stamp>/`. |
| 6 | `06_MPC_Controller/tune_mpc.m` | Sweeps the MPC input-rate weight. If it picks a different value than in `create_mpc.m` (now 0.3), put it there. Writes `results/MPC/run_<stamp>/`. `refine_mpc_tuning.m` is optional; `test_mpc.m` and `test_mpc_kalman.m` still use the old noise, skip them. |
| 7 | `07_CL_validation_no_jamming/run_comparison.m` | MPC and LQG with ARX1-3, seeds 301-330, no jamming (about 15 min). Writes `results/nominal_comparison.mat`, `_runs.csv`, `_full.mat` and `ARX1-3.png`. Should show no angle or input violations. |
| 8 | `08_Jamming/Test_Kalman_Filter_Jam.m` | Open-loop filter test in a jam: how fast each filter's prediction error grows. Writes `kalman_jam_summary.csv` and `figures/kalman_jam`. |
| 8 | `08_Jamming/run_jamming_comparison.m` | Same runs as step 7 with the angle jammed from 5 s, plus an unjammed twin per run (about 20 min). Prints the constraint holdover and the drift holdover (delta 1, 2, 3, 4, 6 deg). **Note:** it writes into another folder, `10_Holdover_time_uncertainty/results/jamming_comparison*`. |
| 8 | `08_Jamming/plot_paths.m` | Paper figure: reference and true angle for ARX1-3, LQG and MPC, jammed and unjammed, seed 301 (about 1 min). Saves `08_Jamming/figures/paths_seed301.pdf` (used in the paper) and `.png`. |
| 8.5 | `08.5_Jamming_Hardware/` | LQG jamming test on the rig (run 20 Dec). Follow its `README.md`. Per model: set the same `model_name` in `make_hw_lqg.m` and `run_hw_lqg_test.m`, run `make_hw_lqg.m` (writes `hw_lqg_ARXn.mat`, sets the build folder to `C:\sl_build`), then build and deploy `Bicopter_LQG_jam.slx` (the controller is compiled into the board, so rebuild for every model), then `run_hw_lqg_test.m` with `run_jam = false` and then `true`. The board measures its own operating point y0 for 3 s at u = 0 before each run, so the battery level does not need a fixed y0. Each run is saved in `runs/<model>_<jam/nojam>_s<seed>_<stamp>` (`.csv`, `.mat`, `.png`, `_raw.mat`); set `reanalyse = true` and `raw_file` to recompute the printed numbers from a saved run. `plot_rig_paper.m` makes the paper figure `figures/rig_lqg_jam.pdf` from the six runs listed below. `measure_y0.m` is obsolete. |
| 8.5 bonus | `08.5_Jamming_Hardware_MPC_as_bonus/` | MPC jamming test on the rig, with the MPC solved on the PC over WiFi. Follow its README: build and deploy `Bicopter_MPC_pc.slx` once (one build for all models), then `run_hw_mpc_test.m` per model (it measures y0 itself in the first 3 s). It prints the share of time the motors were off for lack of packets: any motors-off time makes the run invalid. Only one pair worked (ARX1, `runs/valid/`); the runs in `runs/invalid/` failed on WiFi dropouts and are kept only as a record. |
| 9 | `09_Holdover_and_baseline/run_baseline_comparison.m` | Kalman predictor against the hold-last-measurement baseline, both jammed (about 25 min). Writes `results/baseline_comparison.mat`, `_runs.csv` and `baseline_drift.png`. |
| 10 | `10_Holdover_time_uncertainty/run_ladder_holdover.m` | All 51 ladder models jammed and unjammed, seeds 301-310. Estimation error, drift and constraint failures against model fit and gain error. Runs LQG and MPC by default (LQG about 2 min, MPC much longer); set `controllers = {'LQG'}` for a quick run, but the paper's ladder table uses both. Writes `results/ladder_holdover.png/.mat/_runs.csv`. The folder also holds the holdover functions used by steps 8-10 (`calculate_holdover_time.m`, `calculate_drift_holdover.m`). |



## Where the shared settings live

- Noise (simulation and Kalman filters): `03_Parameter_estimation/noise_settings.m`
  (`noise_settings()` for simulation, `noise_settings("rig")` on the rig).
- Reference path (random +-5 deg steps, one at the jam start):
  `07_CL_validation_no_jamming/reference_path.m`.
- Jam window: `08_Jamming/jamming_mask.m`.
- Closed-loop simulation used by steps 7-10:
  `07_CL_validation_no_jamming/simulate_closed_loop.m`.
- Controller weights: `05_LQG_Controller/create_lqg.m` (R) and
  `06_MPC_Controller/create_mpc.m` (rate weight).

## Files that are not on GitHub

`*_full.mat` (all simulations of a comparison run, over 100 MB) are left out by
`.gitignore`. Rerun step 7 or 8 to get them back. The raw tuning folders
`run_*/`, Simulink build output and `*.autosave`/`*.asv` files are left out too.

