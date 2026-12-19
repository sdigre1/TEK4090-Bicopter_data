# Step 3: Parameter estimation (noise levels, Kalman filter Q and R, model uncertainty)

Run `Estimate_noise_and_uncertainty.m` (any current folder). It reads ARX1-ARX3
from `01_ARX_identification/` and the two rig runs from `00_Collect_IO_data/`,
and writes everything into this folder.

What it estimates, all from the rig data:

1. **Noise levels for the simulation.** The disturbance on the validation run
   (measured angle minus the ARX1 simulation) is split at the edge of the
   excited band, 1.67 Hz. Below: real angle motion, modelled as a white
   input-equivalent torque disturbance `d` with std `sigma_d` [PWM], entering
   like the input (`x(k+1) = A x + B (u + d)`). Above: measurement noise
   (accelerometer vibration), white with variance `R_v` [rad^2].
   Part of the residual below 1.67 Hz is driven by the input (ARX1's own model
   error and the arm's nonlinearity at large swings); it shows as coherence
   between u and the residual. So `sigma_d` is taken from 0.05-0.3 Hz, where
   that coherence is at the noise floor. `sigma_d_upper` counts all of the
   residual below 1.67 Hz as disturbance: a pessimistic bound for a
   sensitivity check.
2. **Kalman filter Q and R.** `Q = sigma_d^2 * B*B'`, `R = R_v`. The filter
   with ARX1 is run on the real validation run for a grid of scale factors on
   Q and R; NIS near 1 means Q and R agree with the data. Also reported: the
   0.5 s open-loop prediction error from the filtered state (what a 0.5 s jam
   leaves).
3. **Model uncertainty.** 200 plants drawn from the parameter covariance of
   each of ARX1, ARX2 and ARX3, scored like the ladder (fit vs ARX1, DC gain
   ratio). Step 10 can use them to propagate model uncertainty.

Outputs:

| File | Contents |
|---|---|
| `noise_parameters.mat` | `sigma_d`, `sigma_d_upper`, `R_v`, `Q_arx1`, `Q_kf_scale`, `R_kf_scale`, `noise_info` |
| `ARX_samples.mat` | `Samp.ARX1/ARX2/ARX3` (sampled `a`, `b`, fit, DC ratio, stability), `samp_info` (ARX1 covariance) |
| `step3_summary.csv` | The main numbers |
| `step3_kalman_check.csv` | NIS, innovation RMS and 0.5 s prediction error for each Q/R scale |
| `figures/step3_noise_and_uncertainty.pdf/.png` | (a) disturbance spectrum: rig, noise model, today's simulation; (b) model uncertainty against the ladder |

**Using the numbers in later steps.** Call `NS = noise_settings();` (in this
folder) instead of typing noise levels into a script. It reads
`noise_parameters.mat` and gives `NS.sigma_d` (and `NS.sigma_d_upper`), `NS.R_v`, `NS.Q_kf(B)`
(`sigma_d^2*B*B'` for a model's own `B`), `NS.R_kf`, and the rig scales
`NS.Q_rig_scale`, `NS.R_rig_scale`. Steps 4-10 all take their noise from it.

Caveat: the ARX residuals are not white (the 10-tap moving average of the
angle shows at lags 10 and 20), so the covariances and NIS are approximate.

Not covered: physical parameters (J, b, tau_g of the arm equation). The paper
uses black-box ARX models.
