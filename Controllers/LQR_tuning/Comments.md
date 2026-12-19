# LQR tuning report

Nominal LQG simulations using ARX1 as common simulated plant. Q_LQR = C'C; R_LQR swept over 1 positive values. Fixed KF Q = 0.0001 I, R = 0.0003. Plant Q = 1e-05 I, sensor R = 0.0001. Reference 2 deg at 0.2 Hz; duration 20 s; input limit +/-7; angle limit +/-0.3 rad. No jamming.

All candidates use identical noise sequences for each seed, not identical trajectories because control differs. LQR uses a constant-reference prefilter and saturated input; the applied input feeds the estimator. Failed designs and nonfinite trajectories are rejected. Selection requires zero angle violations, zero failed simulations and zero saturation samples on all tuning trials, then minimizes mean tracking RMSE; ties favor lower RMS input.

## Selected weight

R_LQR = 0.0001; Q_LQR = C'C. Training mean RMSE = 2.50999 deg; worst-run RMSE = 3.49979 deg; total saturation samples = 0; mean RMS input = 2.79909.

## Independent validation

| Model | Mean tracking RMSE (deg) | Worst run (deg) | Angle violations | Saturation samples | RMS input | Failures |
|---|---:|---:|---:|---:|---:|---:|
| ARX1 | 2.28674 | 2.87144 | 0 | 0 | 2.20317 | 0 |
| ARX2 | 2.46663 | 3.15576 | 0 | 0 | 2.61486 | 0 |
| ARX3 | 2.8638 | 3.59686 | 0 | 0 | 3.61684 | 0 |

## Limitations

Finite simulations do not prove stability or holdover performance. ARX1 as plant favors its matching controller. Noise covariances and limits are assumed simulation settings, not measured hardware specifications. The reference prefilter targets constant references, not exact sinusoidal tracking. No jamming was used. R is optimal only within the tested grid and criterion.
