# LQR tuning report

Nominal LQG simulations using ARX1 as common simulated plant. Q_LQR = C'C; R_LQR swept over 7 positive values. Rig noise (step 3): input disturbance sigma_d = 14.9 PWM, sensor R_v = 0.0012 rad^2; each model's Kalman filter uses Q = sigma_d^2*B*B' (own B) and R = R_v. Reference: seeded random steps within +/-5 deg (reference_path.m); duration 20 s; input limit +/-15; angle limit +/-0.3 rad. No jamming.

All candidates use identical noise sequences for each seed, not identical trajectories because control differs. LQR uses a constant-reference prefilter and saturated input; the applied input feeds the estimator. Failed designs and nonfinite trajectories are rejected. Selection requires zero angle violations, zero failed simulations and zero saturation samples on all tuning trials, then minimizes mean tracking RMSE; ties favor lower RMS input.

## Selected weight

R_LQR = 0.0003; Q_LQR = C'C. Training mean RMSE = 2.97474 deg; worst-run RMSE = 4.33638 deg; total saturation samples = 0; mean RMS input = 3.91062.

## Independent validation

| Model | Mean tracking RMSE (deg) | Worst run (deg) | Angle violations | Saturation samples | RMS input | Failures |
|---|---:|---:|---:|---:|---:|---:|
| ARX1 | 2.63627 | 3.26412 | 0 | 0 | 3.26988 | 0 |
| ARX2 | 2.64371 | 3.31243 | 0 | 0 | 3.23112 | 0 |
| ARX3 | 3.41487 | 4.14054 | 0 | 0 | 5.17678 | 0 |

## Limitations

Finite simulations do not prove stability or holdover performance. ARX1 as plant favors its matching controller. Noise levels are measured on the rig (step 3) but modelled as white. The input limit +/-15 is the identification amplitude of the rig runs, not the actuator range. The reference prefilter targets constant references, not exact sinusoidal tracking. No jamming was used. R is optimal only within the tested grid and criterion.
