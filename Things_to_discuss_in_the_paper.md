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

## 9. The battery on the rig: operating point and gain (step 8.5)

The open-loop ID and VAL runs (19 Dec) were made back to back on one charge
and detrended, so the ARX models describe deviations around that day's
operating point (y0 = 14.09 deg at u = 0). The battery mainly set where that
point was, not the identified dynamics. On the rig tests it adds two errors:
- Offset: the angle at u = 0 moves with the charge. On the old set the arm sat
  1.7-2.4 deg above y0 (20 Dec, about 12:40-13:10), drifting down by about
  0.7 deg in 7 min; on the fresh set 5.5 deg above. The controllers have no
  integral action, so this shows directly as tracking offset (mean error
  -2 deg on the old set, -4.9 deg on the fresh one before the fix).
- Gain: thrust per PWM changes with voltage. A fit of the closed-loop rig runs
  gives about 0.87-0.89 x ARX1's gain (rough: closed-loop data, small u).

What we did: from 20 Dec about 14:00 every rig run measures y0 itself at u = 0
before the reference starts (LQG: on the board, mean over 1.5 s after 1.5 s
settling; MPC: on the PC, mean over 1-2 s). Runs before that (ARX1 LQG 12:37 /
12:44, ARX1 MPC 13:06 / 13:11) use the 19 Dec y0 and are not directly
comparable with later runs.

For the paper:
- Say that the battery voltage was not logged, and that y0 was measured at the
  start of each rig run.
- ARX1 is "truth" only in simulation. On the rig, battery and nonlinearity add
  model error for every model, ARX1 included.
- Compare jammed and unjammed runs only in pairs made back to back on the same
  battery, and keep each controller's rig series on one battery set.
- A multimeter reading before and after each series (8.4 V full, stop near
  7.0 V) is a cheap sentence for the methods section.

## 10. First rig jam tests with ARX1 (step 8.5, 20 Dec, old battery, 19 Dec y0)

Seed 301, jam from 10 s to 25 s (15 s), angle limit +-17.2 deg.
- LQG on the board: tracking 3.5-4.1 deg unjammed and 3.33 deg during the
  jam (3.53 before it), so the jam costs nothing for tracking, as in the
  simulation. Prediction error of the filter during the jam 3.10 deg RMS
  (9.8 deg max), against about 2.1 deg in the simulation: the rig's model
  error is larger than the simulated noise (one-step prediction 1.4-1.6 deg
  against 0.85). Max angle 14.6 deg, constraint holdover censored >= 15 s.
  The board runs exactly the offline copy of the controller (u difference
  0.005 PWM).
- MPC solved on the PC over WiFi: same picture (tracking 3.37 unjammed,
  3.94 / 3.95 before / during the jam, prediction error 3.42 deg, max 11.4
  deg, censored >= 15 s). Method caveats for the paper: the board's samples
  reach the PC in pairs about every 20 ms, so u is updated about every 20 ms
  and applied 3-4 samples (30-40 ms) after the angle it was computed from,
  while the MPC assumes 1 sample. The filter uses the u the board reports it
  applied, so the estimate stays correct. TCP needed Nagle switched off
  (tcpclient 'EnableTransferDelay' false); without it the motors cut out for
  up to 1.9 s. Runs with any motor cut-out (no packet for 0.2 s) are invalid;
  one WiFi dropout of 1.4 s spoiled a run even with Nagle off.
- Fresh battery, first MPC run with the y0 measurement (20 Dec 14:04): y0 at
  u = 0 was 21.35 deg, 7.3 deg above the 19 Dec value. So the rig now works
  around a different point of the arm's nonlinear curve (gravity torque grows
  with the angle) than the one ARX1 was identified at: one more source of
  rig model error. The run itself was invalid: two WiFi dropouts of 1.1 and
  1.4 s cut the motors (9.4 % of the run). The phone hotspot is the weak link
  for the PC-in-the-loop MPC; the LQG runs on the board and does not need it.
- First LQG run with the board measuring y0 (fresh battery, 20 Dec 14:42,
  ARX1 unjammed): y0 = 21.9 deg, controller on the board identical to the
  offline copy (u difference 1e-12 PWM), 1 sample without a packet, max angle
  13.7 deg. Tracking 4.33 deg RMSE with the arm 2.2 deg below the reference on
  average, and asymmetric: steps down overshoot (r -4.6 -> -9.0 deg, r -2.5 ->
  -6.1) while steps up fall short, and the offset grows to 4.7 deg in the last
  5 s. Likely the nonlinearity at the higher operating point (gravity torque
  differs on the two sides) plus the battery sagging during the run. Again:
  on the rig even ARX1 has a clear model error; without integral action it
  shows as offset.
- Its jammed pair (14:45, 3 min later): y0 = 17.2 deg, 4.7 deg lower than
  3 min earlier. A fresh set loses voltage fast in its first minutes, so the
  per-run y0 matters (the angle wobbles +-2 deg at u = 0, so one y0 is good to
  about +-1 deg). With it the arm tracks without offset before the jam (mean
  error 0.1 deg, RMSE 3.13 deg). During the jam: tracking 4.11 deg, prediction
  error 3.77 deg RMS (12.4 max), and its mean wanders by +-2-4 deg over 3 s
  windows: a slow disturbance (thrust drift, nonlinearity) that the model
  does not have, so the predictor drifts with it. Max angle 11.8 deg,
  constraint holdover censored >= 15 s.
- The drift-from-twin holdover (item 6, simulation) does not carry over to
  the rig: two rig runs never share the noise, and these two already differ
  by 4.6 deg RMS before the jam. On the rig, report constraint holdover, the
  prediction error during the jam, and tracking before vs during the jam in
  the same run.
- MPC rig retry (20 Dec 15:43-15:48, ARX1 unjammed, same script and build):
  the WiFi link got steadily worse through the afternoon (gaps > 100 ms per
  run: 1, 4, 8, 43, 50; motors off 0, 0, 9, 34, 36 %), with the PC solve time
  unchanged (2 ms) and charger, power mode, Low Power Mode and OneDrive ruled
  out. MPC rig runs stopped there. For the paper: MPC results from simulation;
  the two valid ARX1 MPC rig runs (13:06, 13:11, 08.5_..._MPC_as_bonus/runs/valid) only as a
  feasibility check of PC-in-the-loop MPC with ~35 ms delay. A direct link
  (laptop as hotspot) would be the fix for future work.
- DECIDED (Sigurd, 20 Dec 16:05): the rig MPC result is the ARX1 pair
  13:06 / 13:11 (ARX1_nojam_s301_N1_261220_130654, ARX1_jam_s301_N1_261220_131137,
  08.5_..._MPC_as_bonus/runs/valid), the only valid MPC rig runs; everything else about MPC comes
  from the simulation. That pair is usable with caveats: old battery, y0 from
  the 19 Dec ID run (no per-run y0), u updated about every 20 ms with 30-40 ms
  delay. It was made on the same battery state as the ARX1 LQG pair 12:37 /
  12:44, so those two pairs can be compared directly: LQG tracking 3.53 / 3.33
  deg before / during the jam, prediction error 3.10 deg; MPC 3.94 / 3.95 deg,
  3.42 deg; both censored >= 15 s (max angle 14.6 / 11.4 deg).
- Invalid MPC rig runs (motors cut out, do not use; moved to runs/invalid): 125946 and 130146 (Nagle
  still on), 140429, 154347, 154814, 160143 (0.4 % off), 160341 (1.0 % off).
  The last two, on a second phone's hotspot, were close but still had
  cut-outs of 0.25-0.3 s.
- These ARX1 runs are before the per-run y0 measurement (item 9): redo them
  with ARX2/ARX3 on one battery set for the comparison across models.

## 11. LQG on the rig for ARX1-ARX3, jammed and unjammed (step 8.5, 20 Dec 14:42-15:04)

Six runs on one fresh battery set, seed 301, jam 10-25 s, y0 measured by the
board at the start of each run, one run per condition (runs/ARX*_s301_261220_14*
and _15*). All six valid: controller on the board = offline copy, one sample
without a packet, no saturation (max |u| 7-9 PWM).

| Model | y0 [deg] nojam / jam | tracking 0.5-10 s / 10-25 s, jammed run [deg] | prediction error before / during jam [deg] | max angle nojam / jam [deg] | settled angle / reference |
|---|---|---|---|---|---|
| ARX1 | 21.9 / 17.2 | 3.13 / 4.11 | 1.30 / 3.77 (max 12.4) | 13.7 / 11.8 | 1.10 / 0.92 |
| ARX2 | 13.8 / 17.7 | 3.53 / 4.44 | 2.13 / 4.05 (max 14.8) | 15.0 / 15.2 | 1.26 / 0.90 |
| ARX3 | 13.7 / 15.8 | 3.79 / 3.78 | 2.96 / 3.46 (max 14.0) | 18.2 / 18.4 | 2.03 / 1.83 |

(Settled angle / reference: slope of the mean angle in the last 0.5 s of each
hold against the reference step, nojam / jam run.)

Research question 1 (how long within constraints under the jam):
- ARX1 and ARX2: no limit broken, constraint holdover censored >= 15 s.
- ARX3: the limit (17.2 deg) is broken 2.25 s after the jam starts (12.25 s,
  peak 18.4 deg), but the unjammed run breaks it at the same reference step
  (11.77 s, peak 18.2 deg). The step of +4.5 deg at 10.8 s peaks at about
  4x the reference (18 deg). So the failure comes from the model, not from the jam:
  the same pattern as the simulation ladder (item 8), where poor models fail
  with or without the jam.

Research question 2 (does it depend on model quality):
- Yes, but through the unjammed loop: ARX3 (DC ratio 0.61) makes the LQG push
  about twice as hard as needed (settled angle 1.8-2.0 x the reference, the
  simulation predicts 1/0.61 = 1.6 x), and that uses up the margin to the
  limit. ARX1 and ARX2 settle at 0.9-1.3 x.
- The filter's prediction error during the jam is about the same for all three
  on the rig (3.5-4.1 deg RMS), unlike the simulation (2.1 / 2.2 / 2.9 deg).
  On the rig a slow thrust drift that no model contains dominates it. Before
  the jam the ordering is clear (1.3 / 2.1 / 3.0 deg): ARX3's one-step
  prediction is already as poor as its jammed prediction, so the jam costs
  ARX3 the least (+0.5 deg against +2.5 for ARX1).
- Tracking: the jam adds about 1 deg for ARX1 and ARX2 and nothing for ARX3.

Caveats for the paper:
- One run per condition: differences under about 1 deg are within run-to-run
  spread. The two ARX1 unjammed runs on the old battery already differed by
  0.5 deg in tracking.
- The battery moved y0 from 21.9 to 13.7 deg over 20 min and not monotonically;
  the y0 measurement itself is good to about +-1-2 deg (the arm wobbles at
  u = 0). The unjammed runs of ARX2 and ARX3 have a mean offset of -2 to -4 deg
  before 10 s, the jammed runs only 0.1-0.9 deg, so compare tracking within a
  run (before vs during the jam), not across runs.
- The rig runs around 14-22 deg instead of 14 deg, so even ARX1 has model error
  (item 10).
- More seeds (e.g. 302, 303) per model would turn the one-run numbers into a
  spread; the ARX3 failure is the robust finding (both runs, 1 deg over the
  limit).

## 12. Three short analytical results that explain the simulation (Section IV-B draft)

Computed from the impulse response g_j = C A^(j-1) B of ARX1.mat (the
simulated plant), with the input disturbance x+ = A x + B (u + d),
sigma_d = 14.86 PWM. Written up in Section_4_v1.tex (IV-B, Results 1-3).

- Input authority: sum|g_j| = 1.13 deg/PWM, so with |u| <= 15 the input
  alone can move the angle at most 16.9 deg, below the 17.2 deg limit. A
  violation always needs a disturbance contribution of the same sign, and
  that contribution is the same in every configuration, jammed or not. This
  is why no simulated run on ARX1-3 ever broke the limit.
- Floor on the jammed prediction error: while jammed, u no longer depends on
  future disturbances, so E[eps^2] >= sigma_d^2 * sum_{j<=n} g_j^2, which tends
  to (2.17 deg)^2 (92 % of it after 0.5 s). Averaged over a 15 s jam this
  predicts 2.14 deg; step 8 gives 2.12 deg for ARX1. No estimator without
  measurements can do better, for any model or controller. Model error adds
  a term that, for a near-constant input, is (1 - kappa) * DC gain * u, so the
  DC-gain error predicts the jammed error better than the fit (ladder: corr
  0.89 vs -0.83).
- Drift needs a change of input: twins share x0, d and v, so
  |theta - theta_nom| <= sum|g_j| * max|u - u_nom|. A drift of delta deg
  needs the jammed input to differ from the twin's by at least 0.89*delta PWM.
  Drift therefore measures how much the controller acts on the measurements
  the jam removes, not model quality (ARX3 drifts least). A jam-caused limit
  violation needs the twin to come within the drift of the limit, which
  matches the ladder (jam-caused peaks 17.19-17.46 deg, twins 16.32-17.07).

These are exact for the simulation (plant = ARX1) and only approximate on
the rig (nonlinear arm, operating point moves with the battery).

Rig caveat found while writing the results (adds to item 11): in the same
10-25 s window the unjammed runs had tracking RMSE 4.31 / 3.97 / 4.78 deg
(ARX1/2/3) against 4.11 / 4.44 / 3.78 deg in the jammed runs. Within a run
the jam adds at most 1 deg, which is the same size as the run-to-run
differences (unjammed runs had mean offsets of 2-4 deg before the jam). The
paper should say the rig jam effect on tracking is within the run-to-run
spread, and that more seeds would be needed to resolve it.

## 13. MPC on the rig: one valid pair, used as a feasibility check (20 Dec)

Only ARX1_nojam_s301_N1_261220_130654 and ARX1_jam_s301_N1_261220_131137
(08.5_Jamming_Hardware_MPC_as_bonus/runs/valid/) are valid: longest input gap
13 samples, motors never stopped. The other seven runs (runs/invalid/) had
input gaps of 20 samples (0.2 s) or more, which stops the motors: two before
Nagle was switched off, five later attempts with the per-run y0 calibration on
two different phone hotspots (14:04, 15:43, 15:48, 16:01, 16:03).

The valid pair is on the first battery with y0 = 14.09 deg from the ID run,
so it is compared with the LQG pair on the same battery and y0
(08.5_Jamming_Hardware/runs ARX1 123746 / 124419), all windows from 2 s:

| | LQG N | LQG J | MPC N | MPC J |
|---|---|---|---|---|
| tracking RMSE 2-10 s (deg) | 4.24 | 3.53 | 3.42 | 3.73 |
| tracking RMSE 10-25 s (deg) | 4.02 | 3.33 | 3.19 | 3.95 |
| prediction error in jam (deg) | - | 3.10 | - | 3.42 |
| max angle (deg) | 14.9 | 14.6 | 10.2 | 11.4 |

Both keep the limit through the 15 s jam (censored). The jam/no-jam tracking
difference in the same window is -0.69 deg (LQG) and +0.76 deg (MPC): within
run-to-run spread. The paper (Section_4_v1, Table V) uses this pair as a
feasibility check only; the MPC comparison rests on the simulation. The rig MPC
also differs from the simulated one: u updated about every 20 ms with 30-40 ms
round-trip delay (item 10).

## 14. Impulse-response error eta_g (Table I), now computed in the repo (20 Dec)

02_ARX_quality_models/Compute_impulse_error.m computes eq. (8) from the saved
A, B, C of each model against ARX1 (5000 samples, the tail is negligible;
checked in Python on the same .mat files):

| | ARX1 | ARX2 | ARX3 |
|---|---|---|---|
| eta_g | 0 | 0.917 | 1.485 |
| kappa | 1 | 1.049 | 0.612 |

- Table I says 1.49 for ARX3; 1.485 rounds to **1.48**. ARX2 (0.92) and kappa
  match. Fix Table I (Section_3_v1.tex) to 1.48.
- eta_g > 1 for ARX3 means the summed error in its impulse response is larger
  than ARX1's whole impulse response, although the fit is still 50 %: eta_g
  punishes the high-frequency part (ARX2/3 have 15-30 dB more gain above
  3 Hz, item 1) that the fit hardly sees.
- Ladder (51 models, mean per noise level): eta_g 0.39 (alpha 0.25, fit 84 %),
  0.96 (0.75, 67 %), 1.47 (1.5, 56 %), 1.82 (2, 47 %), 2.50 (3, 33 %).
  Correlation with fit -0.89, with |kappa - 1| 0.81. Could be used as a third
  quality axis in the ladder results, but the paper already has fit and kappa.
