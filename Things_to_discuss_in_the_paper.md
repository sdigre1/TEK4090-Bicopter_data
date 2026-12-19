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
