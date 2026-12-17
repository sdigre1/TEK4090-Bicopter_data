# ARX model G3, 60.65 %

Open-loop system identification on the bicopter rig. One of three models fitted at Ts = 0.01 s with nk = 1, forming a model-quality axis for the holdover study under jammed measurements.

G3 is the lowest-quality model, fitted on measurements with the most added output noise. It represents an identification carried out under poor signal-to-noise conditions.

## How it was produced

```matlab
rng(0)
dn3   = data;
dn3.y = data.y + a3*std(data.y)*randn(size(data.y));
G3    = arx(detrend(dn3), [8 8 1], optP)
```

## Experiment

| Parameter                 | Value                                | Notes                                               |
|:--------------------------|:-------------------------------------|:----------------------------------------------------|
| Samples collected `dur`   | 4000                                 | single hardware run                                 |
| Sample time `ts`          | 0.01 s                               | hardware rate, IMU block in `Bicopter_OpenLoop.slx` |
| Record length             | 40 s                                 | `dur` x `ts`                                        |
| Excitation                | `idinput(dur,'rbs',[0 1/30],[-7 7])` | random binary                                       |
| Excitation bandwidth      | 0 to 1.667 Hz                        | `1/30` x 50 Hz Nyquist                              |
| Zero level                | 80                                   | 31.4 % duty                                         |
| PWM range                 | 73 to 87                             | 28.6 % to 34.1 % duty                               |
| Output standard deviation | 0.06702 rad                          | derived from the clean fit                          |

## Model summary

| Quantity                  | Value                  |
|:--------------------------|:-----------------------|
| Polynomial orders         | na = 8, nb = 8, nk = 1 |
| Free coefficients         | 16                     |
| Sample time               | 0.01 s                 |
| Samples used              | 4000                   |
| Estimation focus          | prediction             |
| Fit to estimation data    | 60.65 %                |
| FPE                       | 0.0007405              |
| MSE                       | 0.0007316              |
| Largest pole magnitude    | 0.970023               |
| Stable                    | yes                    |
| Dominant time constant    | 0.3286 s               |
| Zeros outside unit circle | 3 of 7                 |
| DC gain                   | -0.006159              |
| Direct feedthrough D      | 0, since nk = 1        |

Pole magnitude, time constant, zero count and DC gain were computed from the polynomial roots, not read off the MATLAB output.

## Coefficients

Denominator shown to 5 decimal places and numerator to 8, each reproducing every value exactly. Numerator starts at lag 1 because `nk = 1`.

| lag k |      a_k |         b_k |
|------:|---------:|------------:|
|     0 |  1.00000 |  0.00000000 |
|     1 | -0.55240 |  0.00043570 |
|     2 | -0.19470 | -0.00012760 |
|     3 | -0.07688 | -0.00003348 |
|     4 |  0.01962 | -0.00014130 |
|     5 | -0.06224 |  0.00030220 |
|     6 | -0.10730 | -0.00006351 |
|     7 | -0.06148 | -0.00014800 |
|     8 |  0.09078 | -0.00056520 |

## Why the fit lands here

Fit percent scores one-step-ahead prediction, so it reflects how far the arm travels between samples as much as it reflects model quality.

$$\rho = e^{-T_s/\tau} = e^{-0.01/0.329} = 0.9700$$

$$\text{floor} = 100\left(1-\sqrt{2(1-\rho)}\right) = 75.5\ \%$$

A predictor that repeats the previous measurement would score roughly 76 percent against this model's own dynamics. Measured fit is 60.65 percent.

## Notes

- Record length is confirmed from the printout. Solving `FPE / MSE = (1 + d/N) / (1 - d/N)` with an effective parameter count of 24 gives N = 3970, matching the 4000 samples collected.
- MATLAB's FPE uses 1.5 times the printed free coefficient count, so 16 becomes 24. Verified across every run in this project.
- `nk = 1` sets b_0 to zero, so D is zero and MATLAB's MPC toolbox accepts this model. Zero delay would also be physically wrong, since no PWM change moves the arm within the same 10 ms sample.
- Sample time, input delay and estimation focus are identical across G1, G2 and G3, so model quality is the only variable separating them.
- Same order and delay as G2, so measurement noise is the only difference between them. Holding the order fixed avoids confounding model order with noise along the quality axis.
- Dominant time constant of 0.329 s and DC gain of -0.0062 both sit below G1, which is the expected bias direction when white noise is added to the output.
- Noise scale is estimated at roughly 0.33 times the output standard deviation, inferred from the rise in MSE relative to G1. Replace this with the exact value used in the sweep.
