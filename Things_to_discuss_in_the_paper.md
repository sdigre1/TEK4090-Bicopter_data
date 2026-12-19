# Things to discuss in the paper

Points to bring up in the paper. Add a new section for each point: what we
saw, where the numbers come from, and what the paper should say.

## 1. The model-quality ladder is mostly a gain ladder

*Added 19 Dec 2026. Source: `1_ARX_identification/ARX_ladder_summary.csv`
(step 1) and Fig. 6 of `2_ARX_quality_models/Compare_ARX_Models.m`.*

**What we see.** We degrade the models by adding white noise to the measured
angle before the ARX fit. The added noise does not just make the models
randomly wrong. It biases them in one direction. Every degraded model
underestimates the DC gain and has a faster dominant pole than ARX1, and
the bias grows steadily with the noise level:

| Added noise / std(y) | 0 (ARX1) | 0.5 | 1.0 | 1.5 | 2.0 | 3.0 |
|---|---|---|---|---|---|---|
| Fit vs ARX1 [%], mean of 5 seeds | 100 | 87.9 | 71.7 | 57.2 | 45.9 | 31.3 |
| DC gain / DC gain of ARX1 | 1.00 | 0.86 | 0.68 | 0.54 | 0.44 | 0.34 |
| Dominant time constant [s] | 0.54 | 0.45 | 0.34 | 0.26 | 0.20 | 0.13 |

The noisier models also ring for about the first 0.2 s of a step response,
because the noise also corrupts the high-frequency part of the model.

**Why.** This is the known bias of least-squares ARX when the output is
noisy. The noisy past outputs act as regressors with errors in them, so the
AR coefficients shrink toward zero. The result is poles closer to the
origin (faster) and a smaller static gain.

**What the paper should say.**
- RQ2 ("does holdover depend on model quality?") is answered for this kind
  of model error: mainly an underestimated gain and too-fast dynamics, plus
  some high-frequency error. It says little about other error types, such
  as an overestimated gain, a wrong delay or unmodelled resonances.
- The x-axis "fit vs ARX1" therefore moves together with the DC-gain ratio
  (kappa in Sec. II). Show or mention both, so readers can see that the fit
  mostly stands for gain mismatch here.
- An underestimated gain changes how the controller acts: it asks for more
  input than needed (we already saw larger post-jam inputs with ARX3). This
  is the most likely way model quality affects holdover time.
- The added noise is only a tool for degrading the model. It is not a
  physical measurement noise. Its level (0.25-3 x std(y)) should not be
  compared with the sensor noise.

## 2. The rig's noise, and how far today's simulation is from it

*Added 19 Dec 2026. Source: `3_Parameter_estimation/step3_summary.csv` and
Fig. (a) of `3_Parameter_estimation/Estimate_noise_and_uncertainty.m`.*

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
