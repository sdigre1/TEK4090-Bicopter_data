# Things to discuss in the paper

Points to bring up in the paper. Add a new section for each point: what we
saw, where the numbers come from, and what the paper should say.

## 1. What the model-quality ladder changes in the model

*Added 19 Dec 2026, rewritten the same day for the +-15 runs. Source:
`1_ARX_identification/ARX_ladder_summary.csv` (step 1),
`2_ARX_quality_models/figures/ARX_ladder_levels.csv` and
`ARX_comparison_metrics.csv` (step 2).*

**What we see.** We degrade the models by adding white noise to the measured
angle before the ARX fit. With the +-15 data, small amounts of noise change
the shape of the response, and only larger amounts change the gain:

| Added noise / std(y) | 0 (ARX1) | 0.5 | 0.63 (ARX2) | 1.0 | 1.5 | 1.82 (ARX3) | 2.0 | 3.0 |
|---|---|---|---|---|---|---|---|---|
| Fit vs ARX1 [%] | 100 | 73.0 | 69.1 | 63.4 | 55.6 | 50.3 | 46.9 | 32.9 |
| DC gain / DC gain of ARX1 | 1.00 | 1.05 | 1.05 | 0.90 | 0.71 | 0.61 | 0.57 | 0.41 |
| Dominant time constant [s] | 0.26 | 0.32 | 0.36 | 0.34 | 0.27 | 0.26 | 0.21 | 0.13 |

Ladder levels are means over 5 noise seeds; ARX2 and ARX3 are the saved
models (one seed each).

- **Up to about 0.75 x std(y)** (fit 67 % or more) the gain stays right (DC
  ratio 1.0-1.05, single seeds up to 1.14). What changes is the shape.
  ARX1's slowest poles are a lightly damped complex pair (0.961 +- 0.041j),
  which gives an overshoot of about 6 % at 0.8 s (for a +15 PWM step: peak
  -14.9 deg, final -14.1 deg). The noisier models replace this pair with one
  slower real pole (0.32-0.36 s) and no overshoot. ARX2 is in this part.
- **From about 1 x std(y)** the gain falls steadily (DC ratio 0.90 to 0.41)
  and the dominant pole gets faster (0.34 s to 0.13 s). This is the known
  bias of least-squares ARX with a noisy output: the noisy past outputs act
  as regressors with errors in them, so the AR coefficients shrink toward
  zero. ARX3 (DC ratio 0.61) is in this part.
- **High frequencies.** Above about 3 Hz, outside the excited band
  (0-1.67 Hz), ARX2 and ARX3 have 15-30 dB more gain than ARX1. Their step
  responses also start with a short upward spike in the first 0.15 s
  (ARX1 +0.4 deg, ARX2 +1.8 deg, ARX3 +3.8 deg), from a real zero
  outside the unit circle (ARX1 at 1.20, ARX2 1.15, ARX3 1.07; the closer to
  1, the larger the spike). This part of the models is fitted noise, not
  physics.
- With the +-7 data the ladder was a pure gain ladder (DC ratio 0.86 already
  at 0.5 x std(y), time constant 0.54 s to 0.13 s). The larger test signal
  made ARX1 more accurate, so small amounts of noise now mostly blur the
  dynamics instead of shrinking the gain.

**What the paper should say.**
- "Fit vs ARX1" mixes two kinds of model error. ARX2 has the right gain but
  the wrong damping and speed; ARX3 has a gain about 40 % too low. Report
  the DC-gain ratio (kappa in Sec. II) next to the fit.
- In a jam the controller runs open loop on its own model. A wrong gain then
  gives a lasting offset, while a wrong time constant or damping mostly gives
  a transient error. So expect holdover time to follow the gain error more
  closely than the fit. T_h against fit may well be flat between about 65
  and 75 % fit, and drop where the gain starts to fall.
- RQ2 ("does holdover depend on model quality?") is answered for this kind
  of model error: changed damping and speed, a too-low gain, and extra
  high-frequency gain. It says little about an over-estimated gain, a wrong
  delay or unmodelled resonances. The parameter samples of point 4 can cover
  some of that.
- An under-estimated gain makes the controller ask for more input than
  needed (we already saw larger post-jam inputs with ARX3). The extra
  high-frequency gain and the initial spike limit how hard LQG and MPC can
  be tuned on ARX2 and ARX3.
- The added noise is only a tool for degrading the model. It is not a
  physical measurement noise. Its level (0.25-3 x std(y)) should not be
  compared with the sensor noise.

## 2. The rig's noise, and how far today's simulation is from it

*Added 19 Dec 2026. Source: `3_Parameter_estimation/step3_summary.csv` and
Fig. (a) of `3_Parameter_estimation/Estimate_noise_and_uncertainty.m`.*

*These numbers are from the +-7 runs and will be updated once step 3 has
been rerun on the +-15 data.*

**What we see.** On the validation run, the part of the measured angle that
ARX1 does not explain (y minus the ARX1 simulation) has a std of 2.30 deg.
We split it at the edge of the excited band (1.67 Hz):

| Std of the disturbance [deg] | total | below 1.67 Hz | above 1.67 Hz |
|---|---|---|---|
| Rig, validation run | 2.30 | 1.64 | 1.61 |
| Noise model from data (below) | 2.33 | 1.37 | 1.89 |
| Today's closed-loop simulation | 2.55 | 2.21 | 1.27 |

- Below 1.67 Hz the arm really moves (air, motors, cable). We model it as a
  white disturbance on the input, sigma_d = 16.7 PWM, so Q = sigma_d^2 B B'.
  This is more than twice the +-7 PWM test signal, which is why the
  experiment has a low signal-to-noise ratio (u-y coherence 0.5-0.66).
- Above 1.67 Hz it is mostly accelerometer vibration: measurement noise
  R_v = 8.2e-4 rad^2 (1.64 deg std).
- sigma_d depends on how the slowest wander (below about 0.1 Hz, periods
  longer than 10 s) is counted: 16.7 PWM with it, about 13 PWM without. We
  keep it, because a jammed loop cannot correct slow drift.
- Today's simulation (w ~ N(0, 1e-5 I16), v variance 1e-4) has the wrong
  mix: too much slow angle motion and too little sensor noise. This is a
  likely reason why the simulated closed loop looked noisy.

**What the paper should say.** The noise levels in the simulation come
from the rig (sigma_d, R_v), not from tuning. The measurement noise is not
white: the 10-tap moving average puts zeros at 10, 20, 30 and 40 Hz and
leaves the residual correlated at lags 10 and 20. The Kalman filter assumes
white noise, so this is a stated simplification.

## 3. After 0.5 s without measurements, every filter is equally lost

*Added 19 Dec 2026. Source: `3_Parameter_estimation/step3_kalman_check.csv`.*

*These numbers are from the +-7 runs and will be updated once step 3 has
been rerun on the +-15 data.*

**What we see.** We ran the Kalman filter with ARX1 on the real validation
run for 15 combinations of Q and R, and with the filter used in the code
today (Q = 1e-4 I, R = 3e-4). Then we let it predict 50 steps (0.5 s)
ahead without measurements, the same thing it must do in a jam.

- The 0.5 s prediction error is 2.10-2.15 deg for every Q and R, and 2.12
  deg for today's filter. Taking out the measurement noise (1.64 deg)
  leaves about 1.3 deg of real angle error after 0.5 s.
- With Q and R straight from the data the filter is too cautious (NIS 0.51,
  should be 1). Q x 1 and R x 0.3 gives NIS 1.03. Today's filter has NIS
  0.13: it believes its predictions are about 3 times worse than they are.
- Only the ratio Q/R sets the Kalman gain. Rows with the same ratio give
  the same innovations.

**What the paper should say.** During a jam, the estimate drifts mostly
because of the disturbance, which no model can predict, and the filter
tuning hardly matters. Holdover is therefore limited by the disturbance
even for a perfect model. To answer RQ2 cleanly, the effect of model error
should be separated from this floor, for example by also running each
model with the plant disturbance switched off during the jam (same seeds).

## 4. ARX2 is at the edge of ARX1's own uncertainty

*Added 19 Dec 2026. Source: `3_Parameter_estimation/ARX_samples.mat` and
Fig. (b) of `Estimate_noise_and_uncertainty.m`.*

*These numbers are from the +-7 runs and will be updated once step 3 has
been rerun on the +-15 data.*

**What we see.** We drew 200 plants from each model's parameter covariance
(least squares) and scored them like the ladder (fit vs ARX1 on a fresh
input, DC-gain ratio). 95 % ranges:

| Model | Fit vs ARX1 [%], median [2.5, 97.5] | DC ratio, median [2.5, 97.5] |
|---|---|---|
| ARX1 | 88.0 [71.7, 96.9] | 1.00 [0.75, 1.38] |
| ARX2 | 68.7 [54.3, 81.1] | 0.67 [0.48, 0.98] |
| ARX3 | 48.6 [34.0, 62.3] | 0.46 [0.28, 0.70] |

All 600 plants are stable.

- ARX2 (fit 70.8 %) sits at the lower edge of ARX1's own range. Ladder
  levels up to about 1 x std(y) of added noise (fit above about 72 %) are
  as different from ARX1 as another identification run on the same rig
  could have been. ARX3 is clearly outside.
- ARX1's cloud also holds plants with a larger gain than ARX1 (DC ratio up
  to 1.38). The ladder never has those (see point 1).
- The residuals of ARX1 are not white (7 of 30 lags outside the 95 % band,
  -0.29 at lag 20, the MA filter again). The least-squares covariance is
  then only approximate and probably too small.

**What the paper should say.** Report the holdover times of the models
against this spread: differences between models that lie inside ARX1's own
uncertainty should not be called an effect of model quality. The samples
are the natural input for step 9 (propagating model uncertainty to T_h),
and they also cover the over-estimated gains that the ladder misses.
