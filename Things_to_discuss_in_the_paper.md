# Things to discuss in the paper

Points to bring up in the paper. Add a new section for each point: what we
saw, where the numbers come from, and what the paper should say.

## 1. What the model-quality ladder changes in the model

*Added 19 Dec 2026, rewritten the same day for the +-15 runs. Source:
`01_ARX_identification/ARX_ladder_summary.csv` (step 1),
`02_ARX_quality_models/figures/ARX_ladder_levels.csv` and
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

## 2. Most of the rig residual is model error, not disturbance

*Added 19 Dec 2026, rewritten the same day for the +-15 runs. Source:
`03_Parameter_estimation/step3_summary.csv`, the per-band table that
`Estimate_noise_and_uncertainty.m` prints, and a cross-check in Python
(an FIR model identified on the ID run, scored on the validation run).*

**What we see.** On the validation run, the part of the measured angle that
ARX1 does not explain (y minus the ARX1 simulation) has a std of 5.0 deg:
4.6 deg below the edge of the excited band (1.67 Hz) and 2.0 deg above it.
With the +-7 runs it was 2.3, 1.6 and 1.6 deg. But most of the new part is
not disturbance:

| Band [Hz] | 0.05-0.3 | 0.3-0.7 | 0.7-1.2 | 1.2-1.67 |
|---|---|---|---|---|
| Coherence between u and the residual | 0.15 | 0.57 | 0.67 | 0.55 |
| Input noise that would explain it [PWM] | 15 | 32 | 43 | 45 |

- A coherence of about 0.15 is the floor for unrelated signals here (6
  averaged segments). Below 0.3 Hz the residual is not driven by u: it is
  real disturbance, and its level (15 PWM) matches the +-7 runs (16.7 PWM).
- In the excited band more than half of the residual follows u. Two causes:
  ARX1's own model error (an FIR model identified on the ID run predicts the
  validation run with 70 % fit, ARX1 with 62 %; the two differ by 2.3 deg
  std) and the arm's nonlinearity at large swings (the residual's mean moves
  from -2.5 deg at negative angles to +1.7 deg at 20-30 deg).
- Both grow with the input amplitude, which is why the residual doubled from
  +-7 to +-15 while the disturbance stayed at about 15 PWM.
- Measurement noise above 1.67 Hz: R_v = 1.2e-3 rad^2 (2.0 deg std), up
  from 1.6 deg at +-7. More vibration at zero level 90.

**What we use.** Step 3 now takes sigma_d from 0.05-0.3 Hz (about 15 PWM).
Counting all of the residual as disturbance gives sigma_d_upper = 31.7 PWM,
kept as a pessimistic case for a sensitivity check.

**What the paper should say.**
- In the simulation ARX1 is the plant, so it has no model error. The noise
  is only the disturbance and the sensor noise measured on the rig.
- On the real rig, ARX1's own model error and the nonlinearity come on top.
  A jam on the hardware will therefore drift faster than the simulation
  predicts. Say this when comparing simulated and hardware holdover times.
- The measurement noise is coloured by the 10-tap moving average (zeros at
  10, 20, 30 and 40 Hz; residual correlated at lags 10 and 20). The Kalman
  filter assumes white noise: a stated simplification.

## 3. On the rig, 0.5 s without measurements loses everything the filter knew

*Added 19 Dec 2026, rewritten the same day for the +-15 runs. Source:
`03_Parameter_estimation/step3_kalman_check.csv`.*

**What we see.** We ran the Kalman filter with ARX1 on the real validation
run for 15 combinations of Q and R, then let it predict 50 steps (0.5 s)
ahead without measurements, as in a jam.

- The 0.5 s prediction error is 5.0 deg for every Q and R, the same as the
  full simulation error of ARX1 (5.0 deg). After 0.5 s the filter's
  estimate is no better than running ARX1 on u from the start. With the +-7
  runs it was 2.1 deg against 2.3 deg.
- The reason is point 2: the residual is mostly ARX1's model error in the
  0.3-1.67 Hz band, which changes within a fraction of a second, so a
  correct state estimate at the start of a jam does not help for long.
- NIS (should be 1), with sigma_d = 14.9 PWM and R_v from step 3: 0.75 at
  the data Q and R, closest to 1 (0.87) at Q x 3, R x 0.3. On the real rig the
  filter must trust the measurement more, because ARX1's model error acts as
  extra process noise; these are the rig scales of item 5. (The old filter,
  Q = 1e-4 I and R = 3e-4, had NIS 0.17; it is no longer used.)

**What the paper should say.**
- On the hardware, holdover is limited by ARX1's model error after a few
  tenths of a second, whatever the filter tuning. In the simulation it is
  limited by the disturbance only, which is a much softer limit. The two
  must not be compared without saying this.
- To answer RQ2 cleanly in simulation, the effect of the model (ARX1 vs
  ARX2/3 in the controller) should be separated from the disturbance floor,
  for example by also running each model with the plant disturbance
  switched off during the jam (same seeds).

## 4. ARX2 is outside ARX1's statistical uncertainty in fit, not in gain

*Added 19 Dec 2026, rewritten the same day for the +-15 runs. Source:
`03_Parameter_estimation/ARX_samples.mat` and Fig. (b) of
`Estimate_noise_and_uncertainty.m`.*

**What we see.** We drew 200 plants from each model's parameter covariance
(least squares) and scored them like the ladder (fit vs ARX1 on a fresh
input, DC-gain ratio). All 600 plants are stable. Median [95 % range]:

| Model | Fit vs ARX1 [%] | DC ratio |
|---|---|---|
| ARX1 | 92.2 [84.2, 98.1] | 1.00 [0.85, 1.18] |
| ARX2 | 67.4 [57.9, 73.1] | 1.05 [0.76, 1.40] |
| ARX3 | 48.8 [35.2, 61.1] | 0.62 [0.40, 0.93] |

- ARX2's whole fit range lies below ARX1's (73 % against 84 %). With the
  +-7 runs ARX2 was at the edge of ARX1's range. Its gain, however, is well
  inside ARX1's range: ARX2 differs from ARX1 in the shape of the response
  (point 1), not in gain.
- ARX3 is outside ARX1's range in fit. Its gain range only just touches
  ARX1's (upper end 0.93, ARX1's lower end 0.85).
- The covariance only describes the random error of the least-squares fit.
  It misses ARX1's structural error (point 2: an FIR model does about 8
  points better on the validation run). The residuals are also not white (11 of
  30 lags outside the 95 % band, -0.28 at lag 20), so the covariance is
  probably too small.

**What the paper should say.** Ladder levels with a fit below about 84 %
are further from ARX1 than a repeated identification would be, so their
holdover differences can be attributed to model quality. The samples are
the natural input for step 9 (propagating model uncertainty to T_h), but
they understate the real model error of ARX1 on the rig.

## 5. Kalman filter Q and R: measured noise in simulation, rig scaling on hardware

Decided 19 Dec. In every simulation the filters of ARX1-ARX3 use the noise
measured in step 3, Q = sigma_d^2 B B' (each model's own B) and R = R_v
(`noise_settings("sim")`, q = 1, R = 1). The simulated plant has exactly this
noise, so ARX1's filter is the optimal, honest one (step 4: 0.84 deg error,
95 % within 2 sigma, NIS 1.00) and only the model differs between the three
filters.

The tuned common setting (q = 0.3, R = 1 in `tune_kalman_filter`) is a
sensitivity check, not the design: only the ratio q/R matters, ARX1 is best at
ratio 1, ARX2/3 at 0.3 because their filters overestimate their own error
(NIS 0.58 / 0.28). Picking 0.3 for everyone helps ARX2/3 by tuning against a
truth (ARX1) that is not available on the rig.

On the physical rig the filters use `noise_settings("rig")`: Q x 3 and R x 0.3,
the scaling that gave NIS closest to 1 (0.87) on the real validation run
(step 3). It is the same for every model. It says that on hardware the model
error acts as extra process noise, so the filter must trust the measurement
more. For the paper: report the simulation results with the measured noise and
the hardware results with the rig scaling, and say why they differ.

## 6. In simulation the jam costs almost nothing: the loops run on feedforward

Step 8 (20 Dec, +-5 deg random steps, jam from 5 s to 20 s, 30 seeds): no
angle or input violation for any model or controller, so every constraint
holdover time is censored at 15 s. The jammed angle stays close to its
unjammed twin (same seed and noise): median largest gap 0.5 / 0.8 / 0.35 deg
for LQG with ARX1 / ARX2 / ARX3, 1.0 / 2.0 / 0.6 deg for MPC. Tracking RMSE
rises by at most 0.06 deg.

The jam itself works: the estimation error rises from 0.85 deg to about
2.1 deg while jammed, the same as the open-loop jam test. The reason is that
the measurement feedback does very little even without jamming:

- Python check of the LQG loop (R_lqr = 3e-4, measured noise, ARX1 truth): DC
  loop gain 0.07. The feedback part of u is only 0.4 PWM RMS, and it reduces
  the disturbance wander from 2.11 deg (open loop) to 2.04 deg (3 %). ARX2/3
  reduce it by 2 % / 1 %. ARX3 has the smallest gain (|K| 16 against 143 for
  ARX1), so it has the least feedback to lose and drifts least.
- Stronger feedback would not change this much: even R_lqr = 1e-7 only gets
  the wander down to 1.71 deg, with feedback inputs up to 60 PWM.
- The plant is open-loop stable and well damped, and the measured disturbance
  only moves the arm about 2 deg, far inside the 17.2 deg limit. The slow part
  (< 0.05 Hz) in the sim, 0.4 deg, is close to the rig's 0.5-0.7 deg, so this is
  not a missing slow drift.

Answer to the research questions in simulation: the closed loop stays within
its constraints for the whole 15 s jam with every model and both controllers,
and since the plant is stable and the wander stationary, a longer jam would not
change that. Holdover does not depend on model quality here. Model quality
shows up as tracking accuracy (ARX3 about 0.8 deg worse RMSE, a fixed gain
offset from DC ratio 0.61), and that is the same with and without the jam.
Holdover would be limited and model-dependent only for an unstable or
marginally stable plant, a disturbance large compared with the constraint
margin, or a loop that relies on feedback (e.g. integral action against a
constant offset). On the rig every model is imperfect and the residual at
0.3-1.67 Hz is about twice the simulated one (step 3, item 2), so the hardware
jam test is where a model effect could still appear.

## 7. Model-based holdover against a hold-last-measurement baseline (step 9)

Step 9 (20 Dec, same runs as step 8, jam 5-20 s, 30 seeds). The baseline feeds
the Kalman filter the last angle measured before the jam as if it were new.

- No constraint failure with either estimator: constraint holdover >= 15 s
  (censored) for every model and controller, even with the naive baseline.
  The constraints are kept by the stable plant, not by the estimator.
- Estimation error during the jam (mean over seeds, LQG / MPC almost equal):
  predictor 2.1 / 2.2 / 2.9 deg for ARX1 / ARX2 / ARX3, baseline 4.7-4.9 /
  5.1-6.0 / 6.9-7.1 deg. The model-based predictor halves the error for every
  model, even ARX3.
- This is where model quality shows: with the predictor, ARX3's error is
  0.8 deg larger than ARX1's in 30 of 30 seeds (paired), ARX2's 0.1 deg larger
  in 23-25 of 30. The seed spread is small (sd 0.24-0.33 deg).
- Drift from the unjammed twin: the baseline roughly doubles it (median largest
  gap LQG 0.5 -> 0.9 deg, MPC 1.0 -> 1.8 deg with ARX1). Worst case ARX2 MPC
  with the baseline: 4.4 deg, crossing 4 deg after a median 8 s. MPC loses more
  than LQG because it uses more feedback. Drift does not order with model fit
  (ARX2 drifts most, ARX3 least); it follows how much feedback each loop uses.
- Tracking RMSE changes little (at most +0.5 deg, ARX2 MPC with the baseline).

For the paper: in simulation, holdover in the sense of the research question
(stable and within constraints) is unbounded for this stable plant and does
not depend on model quality. Model quality sets how fast the state estimate
degrades during the jam and the tracking offset; the model-based predictor
beats the baseline by a factor of about 2 in estimation error for all models.

## 8. Holdover over the whole model ladder (step 10, uncertainty propagation)

Step 10 (20 Dec, LQG, 51 ladder models = ARX1 + 10 noise levels x 5
identification seeds, 10 noise seeds each, jam 5-20 s, plant ARX1).

- Estimation error during the jam grows steadily as the model gets worse:
  2.19 deg (ARX1) -> 2.40 (fit 63 %) -> 2.94 (51 %) -> 3.28 (47 %) -> 4.07
  (39 %) -> 4.89 deg (33 %). Correlation over the 51 models: -0.83 with fit,
  0.89 with |DC ratio - 1|. The gain error explains it better than the fit.
  The spread (5-95 % over models and seeds) widens from 1.9-2.6 deg at the top
  to 3.1-6.8 deg at the bottom: the uncertainty grows with the model error.
- Constraint holdover is >= 15 s (censored) for every run with fit >= 47 %
  (DC ratio >= 0.57).
- Below that (noise 2.5x and 3x, fit 33-39 %, DC 0.41-0.47) the limit is
  broken, but the jam is not the cause. 6 and 13 of 50 runs break it before the
  jam (the unjammed twin is identical up to then). Of the runs still within
  limits at the jam (44 and 37), 6 and 13 break it during the jam, and the
  unjammed twin breaks it in 9 and 13. Only 2 of the 510 runs break the limit
  because of the jam (L45 seed 309 after 1.3 s, L50 seed 302 after 12.7 s,
  both within 0.6 deg of the twin's peak), and in 5 runs the jam avoids a
  failure that the twin has.
- Drift from the twin stays small (median largest gap 0.3-1.3 deg); 1 deg is
  crossed within the run only at the worst level (median 2.9 s).

For the paper: holdover in the sense of the research question does depend on
model quality, but only through the unjammed loop. A model with a gain error
above about 50 % puts the loop at the angle limit with or without the jam, so
holdover is short because there was no margin to start with. The jam itself
changes the outcome in less than 1 % of runs. What the jam does degrade, in a
model-dependent way, is the state estimate.

MPC on the same ladder (20 Dec, 10 seeds) gives the same picture:
- Estimation error in the jam is the same as with LQG (same filter): 2.19 ->
  4.76 deg, correlation -0.84 with fit, 0.89 with |DC ratio - 1|.
- No limit broken for fit >= 47 % except one run at noise 2x (L40 seed 308).
  Jam-caused failures: 4 of 510 MPC runs (LQG: 2), jam-avoided: 3 (LQG: 5).
  In all six jam-caused cases the jammed peak is 17.19-17.46 deg against the
  17.19 deg limit and the twin's peak is 16.3-17.1 deg: borderline runs that
  the jam tips over by a few tenths of a degree.
- MPC drifts more from its twin than LQG (median largest gap 0.8-2.0 deg
  against 0.3-1.3), because it uses more feedback. Drift is largest for the
  models with DC ratio near 1 or above (more feedback gain) and smallest at
  DC ratio 0.5-0.6, so it reflects how much the loop leans on the measurement,
  not model quality.
