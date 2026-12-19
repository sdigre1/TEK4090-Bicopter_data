# Step 10: Holdover time and model uncertainty

- `calculate_holdover_time.m`: time from jam start to the first angle-limit
  (|theta| > 0.3 rad), input, numerical or solver failure. Called by
  `07_CL_validation_no_jamming/run_comparison.m`.
- `results/`: `run_comparison.m` saves its jamming runs (`run_jamming = true`)
  here. `MPC_vs_LQG_response/` and `MPC_vs_LQG_holdover_time_summary.png` are
  the plots of the MPC vs LQG jamming experiment (19 Dec 2026).

To do:

- The holdover criterion agreed for the paper (Section III): also fail when
  |r - theta| > delta, with delta = 3 x the unjammed ARX1 RMS tracking error;
  T_h = 0 when already outside at jam start; censored at 15 s.
- `simulate_closed_loop.m` clamps u to +-7 before it checks u, so the input
  check can never fire. Check `u_requested` if the input limit should count.
- Propagate model uncertainty with `01_ARX_identification/ARX2_ensemble.mat` and
  `ARX3_ensemble.mat` (no script uses them yet) or the step 3 covariance.
