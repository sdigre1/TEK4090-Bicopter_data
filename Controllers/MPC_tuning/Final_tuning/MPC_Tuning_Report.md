# MPC tuning report

ARX1 is the common simulated plant; ARX1, ARX2 and ARX3 are the internal controller/estimator models. Nominal measurements only (no jamming).

Ts = 0.01 s; Tsim = 20 s; reference 2 deg, 0.2 Hz; limits +/-7 input and +/-0.3 rad angle. Np = 50, Nc = 10.

Fixed KF: Q = 0.0001 I, R = 0.0003. Plant noise: Q = 1e-05 I; sensor R = 0.0001. Output weight = 5; input magnitude weight = 0. Input rate grid = 0.3.

MPC uses the external Kalman filter and current scalar reference (no future reference preview). Input limits are hard, predicted output limits are soft (ECR = 1), input/output scales are 1, slack penalty is 1e5. True angle violations are measured independently. A positive QP iteration count is required; nonpositive counts are conservatively treated as solver failures.

All candidates receive identical exogenous noise for each seed, with trajectories differing because controls differ. A feasible weight has no failed runs, solver failures, true angle/input violations or slack activations above tolerance. Prefer zero input-bound contacts among feasible weights if available; then minimize mean tracking RMSE, using RMS control and RMS input increment as tie breakers. Bound contacts do not themselves violate a hard input constraint.

Training seeds: [1 2 3 4 5 6 7 8 9 10]. Independent validation seeds: [201 202 203 204 205 206 207 208 209 210 211 212 213 214 215 216 217 218 219 220 221 222 223 224 225 226 227 228 229 230]. Zero-output reference-only benchmark = 1.41386 deg RMSE (not an uncontrolled noisy simulation).

## Selected settings (provisional)

Output weight = 5; rate weight = 0.3; input magnitude weight = 0. Selection rule: no contact-free candidate found; selected best feasible tracking. Mean tracking RMSE = 2.45737 deg; RMS control = 3.01591; RMS input increment = 0.0947885; bound contacts = 36.

Best feasible tracking candidate irrespective of bound contacts: rate weight 0.3, mean RMSE 2.45737 deg, contacts 36.

## Independent validation

| Model | Mean tracking RMSE (deg) | Worst run (deg) | Mean RMS input | Mean RMS delta u | Bound contacts | Angle violations | Input violations | Solver failures | Slack samples | Failed runs |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ARX1 | 2.18752 | 2.62261 | 2.81823 | 0.149157 | 254 | 0 | 0 | 0 | 0 | 0 |
| ARX2 | 2.3714 | 2.91701 | 2.84948 | 0.0812558 | 44 | 0 | 0 | 0 | 0 | 0 |
| ARX3 | 2.83802 | 3.4994 | 3.61124 | 0.0528892 | 0 | 0 | 0 | 0 | 0 | 0 |

Validation passed feasibility checks but reached input bounds. Review the tracking/control trade-off before finalizing.

## Limitations

ARX1 as simulated plant favors the matching model. Noise levels and constraints are simulation assumptions. Fixed horizons, scales and weight grid restrict the search; output constraints are soft and cannot guarantee true angle safety under mismatch. Finite nominal simulations do not prove stability or holdover performance. A low tracking RMSE should be assessed against the reference amplitude and noise-free response.
