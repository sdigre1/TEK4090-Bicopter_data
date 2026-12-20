# MPC tuning report

ARX1 is the common simulated plant; ARX1, ARX2 and ARX3 are the internal controller/estimator models. Nominal measurements only (no jamming).

Ts = 0.01 s; Tsim = 20 s; reference: seeded random steps within +/-5 deg (reference_path.m); limits +/-15 input and +/-0.3 rad angle. Np = 50, Nc = 10.

Rig noise (step 3): input disturbance sigma_d = 14.86 PWM, sensor R_v = 0.001204 rad^2; each model's Kalman filter uses Q = sigma_d^2*B*B' (own B) and R = R_v. Output weight = 5; input magnitude weight = 0. Input rate grid = [0.01 0.03 0.1 0.3 1 3 10].

MPC uses the external Kalman filter and current scalar reference (no future reference preview). Input limits are hard, predicted output limits are soft (ECR = 1), input/output scales are 1, slack penalty is 1e5. True angle violations are measured independently. A positive QP iteration count is required; nonpositive counts are conservatively treated as solver failures.

All candidates receive identical exogenous noise for each seed, with trajectories differing because controls differ. A feasible weight has no failed runs, solver failures, true angle/input violations or slack activations above tolerance. Prefer zero input-bound contacts among feasible weights if available; then minimize mean tracking RMSE, using RMS control and RMS input increment as tie breakers. Bound contacts do not themselves violate a hard input constraint.

Training seeds: [1 2 3 4 5 6 7 8 9 10]. Independent validation seeds: [201 202 203 204 205 206 207 208 209 210 211 212 213 214 215 216 217 218 219 220 221 222 223 224 225 226 227 228 229 230]. Zero-output reference-only benchmark = 2.82412 deg RMSE (not an uncontrolled noisy simulation).

## Selected settings (provisional)

Output weight = 5; rate weight = 0.3; input magnitude weight = 0. Selection rule: zero nominal bound contacts preferred. Mean tracking RMSE = 3.16989 deg; RMS control = 4.09856; RMS input increment = 0.209042; bound contacts = 0.

Best feasible tracking candidate irrespective of bound contacts: rate weight 0.01, mean RMSE 2.85102 deg, contacts 1938.

## Independent validation

| Model | Mean tracking RMSE (deg) | Worst run (deg) | Mean RMS input | Mean RMS delta u | Bound contacts | Angle violations | Input violations | Solver failures | Slack samples | Failed runs |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ARX1 | 2.65274 | 3.286 | 3.34024 | 0.203534 | 0 | 0 | 0 | 0 | 0 | 0 |
| ARX2 | 2.73697 | 3.49647 | 3.60558 | 0.203203 | 0 | 0 | 0 | 0 | 0 | 0 |
| ARX3 | 3.56708 | 4.36376 | 5.19221 | 0.183375 | 0 | 0 | 0 | 0 | 0 | 0 |

Validation passed feasibility checks with no input-bound contacts. Review tracking quality before finalizing.

## Limitations

ARX1 as simulated plant favors the matching model. Noise levels are measured on the rig (step 3) but modelled as white. The input limit is the identification amplitude of the rig runs, not the actuator range. Fixed horizons, scales and weight grid restrict the search; output constraints are soft and cannot guarantee true angle safety under mismatch. Finite nominal simulations do not prove stability or holdover performance. A low tracking RMSE should be assessed against the reference amplitude and noise-free response.
