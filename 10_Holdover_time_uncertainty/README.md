# Step 10: Holdover time and model uncertainty

- `calculate_holdover_time.m`: constraint holdover, the time from jam start to
  the first angle-limit (|theta| > 0.3 rad), input, numerical or solver
  failure; censored at the end of the run.
- `calculate_drift_holdover.m`: drift holdover, the time from jam start until
  the jammed angle is more than delta from its unjammed twin (same seed and
  noise).
- `run_ladder_holdover.m`: propagates the identification uncertainty. Every
  model of `01_ARX_identification/ARX_ladder.mat` (ARX1 + 10 noise levels x 5
  identification seeds = 51 models) runs jammed (predictor) and unjammed with
  ARX1 as the plant. Reports, per noise level: estimation error during the jam
  (mean and 5-95 %), drift, constraint failures in the jam, failures the
  unjammed twin also has (not caused by the jam), and holdover times. Saves
  `results/ladder_holdover.mat`, `_runs.csv` and `ladder_holdover.png`. LQG
  only by default (about 2 min); add `'MPC'` to `controllers` for both (slow).
- `results/`: `08_Jamming/run_jamming_comparison.m` saves its runs here
  (`jamming_comparison*`).

Notes:
- The input check uses the clipped u (+-15), so it never fires on its own;
  saturation is reported separately in steps 7-9.
- The corridor criterion |r - theta| > delta from the 18 Dec plan is replaced
  by the drift from the unjammed twin (19 Dec), because without integral action
  the unjammed loop already has a model-dependent offset.
