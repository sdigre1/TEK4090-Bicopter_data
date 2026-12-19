# MPC refinement and tracking diagnostics

Same ARX1 simulated plant and external KF as the original tuning. No jamming. Output weight 5; MV weight 0; Np 50; Nc 10. Rate weights [0.001 0.1 0.3 0.5 0.6 0.7 0.8 0.9 1 10].

Noisy trials use Qplant = 1e-05 I and Rsensor = 0.0001; noise-free trials set the generated process and sensor noise to zero without changing the estimator tuning. The zero-input noisy baseline uses the same plant disturbance sequences, reference and initial state. Positive paired improvement means MPC reduces tracking RMSE relative to that baseline.

Tuning seeds [1 2 3 4 5 6 7 8 9 10]. These are reused tuning seeds, not independent validation. Input constraints +/-7; true angle threshold +/-0.3 rad. No changes to the horizons or the controller implementation are made.

Zero-output reference-only RMSE: 1.41386 deg. Noisy zero-input mean RMSE (finite successful runs only): 2.70933 deg; failed baseline trials: 0.

| Rate weight | Noisy mean RMSE (deg) | Paired improvement (deg) | Noise-free mean RMSE (deg) | RMS input | Peak input | Bound contacts | Noisy feasible | Noise-free feasible |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.001 | 2.19642 | 0.51291 | 0.739064 | 4.38925 | 7 | 13710 | 1 | 1 |
| 0.1 | 2.31833 | 0.390996 | 0.905702 | 3.28109 | 7 | 687 | 1 | 1 |
| 0.3 | 2.45737 | 0.251958 | 1.08409 | 3.01591 | 7 | 36 | 1 | 1 |
| 0.5 | 2.53863 | 0.170696 | 1.20216 | 2.95283 | 7 | 6 | 1 | 1 |
| 0.6 | 2.57939 | 0.12994 | 1.26609 | 2.91863 | 6.97521 | 0 | 1 | 1 |
| 0.7 | 2.61987 | 0.0894624 | 1.33231 | 2.87438 | 6.71153 | 0 | 1 | 1 |
| 0.8 | 2.65859 | 0.0507431 | 1.39822 | 2.81703 | 6.48867 | 0 | 1 | 1 |
| 0.9 | 2.69422 | 0.0151129 | 1.46122 | 2.74524 | 6.5145 | 0 | 1 | 1 |
| 1 | 2.7259 | -0.0165737 | 1.51932 | 2.65956 | 6.48116 | 0 | 1 | 1 |
| 10 | 2.72002 | -0.0106921 | 1.44366 | 0.131705 | 0.619054 | 0 | 1 | 1 |

No final settings are selected automatically. Assess tracking in the noise-free and noisy scenarios, input headroom, constraint satisfaction and performance relative to zero input before choosing a candidate for independent validation. A hard-bound contact is not itself a constraint violation. ARX1 is a proxy plant and favors the matching model; assumed noise may not match hardware. Finite simulations do not establish stability or holdover.
