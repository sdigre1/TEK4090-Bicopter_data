# Kalman filter tuning results

## Method

Common simulated reference plant: **ARX1**. No jamming; known input. Each of the three identified models is used by the existing Kalman filter. All candidates receive identical true and measured signals for a given seed.

- Ts: 0.01 s; duration: 15 s; input: 2.13158 sin(2*pi*0.2*t).
- Plant noise measured on the rig (step 3, noise_settings.m): input disturbance sigma_d = 14.86 PWM; sensor variance R_v = 0.001204 rad^2.
- Q_filter = q * sigma_d^2*B*B' with each model's own B; R_filter = r * R_v. P0 = I. q = r = 1 is the filter that knows the true noise.
- q grid: `[0.1 0.3 1 3 10]`; R grid: `[0.3 1 3]`.
- Tuning seeds: `[1 2 3 4 5 6 7 8 9 10]`; independent validation seeds: `[101 102 103 104 105 106 107 108 109 110]`.
- 15 candidates x 3 models x 10 tuning seeds = 450 trials.
- RMSE and maximum error compare the estimated angle against the simulated true angle, in degrees. The known initial sample is excluded. Coverage is the percentage of samples within two predicted output standard deviations.

## Selected common setting

- q = **0.3**; r = **1** (scales on sigma_d^2*B*B' and R_v).
- Mean tuning RMSE across models and seeds: 1.1716104 deg.
- Worst model mean tuning RMSE: 1.4892623 deg.

Selection minimizes the equally weighted mean of nominal angle RMSE across models and seeds. Exact ties favor r nearest 1, then smaller q. The same scalar tuning policy is selected for MPC and LQG.

## Independent validation

| Model | Mean RMSE (deg) | Worst run RMSE (deg) | Max error (deg) | Raw sensor RMSE (deg) |
|---|---:|---:|---:|---:|
| ARX1 | 0.948892 | 1.01608 | 5.91206 | 2.01061 |
| ARX2 | 1.10014 | 1.1646 | 5.91216 | 2.01061 |
| ARX3 | 1.50177 | 1.53455 | 6.28459 | 2.01061 |

## Interpretation and limitations

The reference plant is a simulation proxy, not measured ground truth. The reference model has an exact nominal dynamics match, which can favor it. The simulated noise levels are measured on the rig (step 3) but modelled as white; the real disturbance and the sensor noise (10-tap moving average) are not white. Q = q*sigma_d^2*B*B' puts the same input disturbance into every model, so the same q means the same physical disturbance. Q and R jointly affect the gain and can trade off, so the selected values are effective tuning parameters, not identified physical covariances. A small nominal angle error does not establish hidden-state accuracy, closed-loop stability or holdover time. Validate both controllers without jamming before conducting the independent holdover experiments.

## Applying the setting

```matlab
NS = noise_settings();
Q = 0.3 * NS.Q_kf(B);
R = 1 * NS.R_kf;
```

Use these filter values for both controller types and all models, subject to validation. Keep the plant noise (noise_settings.m) fixed and separate from the filter scales. The individual optima in best_per_model.csv are diagnostic only.

## Files

- all_trials.csv: every tuning trial (one row per model, pair and seed).
- sweep_summary.csv: per-model candidate statistics.
- common_pair_summary.csv: common candidate ranking.
- selected_settings.csv: selected pair.
- best_per_model.csv: individual optima.
- validation_trials.csv and validation_summary.csv: independent validation metrics.
- validation_timeseries.csv: all validation samples.
- model_metadata.csv and models/: model checks and exact input files.
- sweep_timeseries.csv: every sample of every tuning trial (can be large).
