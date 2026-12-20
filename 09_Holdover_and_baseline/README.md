# Step 9: Model-based holdover and a baseline estimator

Model-based holdover: `04_Kalman_Filter/Kalman_Filter_Predictor.m`
propagates the state and covariance without a correction while
`measurement_available` is false.

Baseline: hold the last valid measurement. While jammed, the same Kalman
filter is fed the last measurement before the jam as if it were new, so it
keeps correcting towards a frozen angle instead of predicting with the model.
Select it with the fifth argument of
`07_CL_validation_no_jamming/simulate_closed_loop.m`:
`simulate_closed_loop(model, controller, jam_start, seed, "hold")`
(default `"predictor"`). Plant, noise draws, reference and jam are the same
for both, so only the estimator differs.

`run_baseline_comparison.m` runs every model (ARX1-ARX3), controller (MPC,
LQG) and seed (301-330) three times: unjammed twin, jammed with the predictor,
jammed with the baseline. It reports both holdover measures from step 8
(constraint: `calculate_holdover_time.m`; drift from the twin > 1, 2, 3, 4, 6
deg: `calculate_drift_holdover.m`) per estimator, saves
`results/baseline_comparison.mat`, `results/baseline_comparison_runs.csv` and
`results/baseline_drift.png` (drift of the first seed).
