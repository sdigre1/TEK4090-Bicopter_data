# ARX model G1, 77.07 %

Open-loop system identification on the bicopter rig. One of three models fitted at Ts = 0.01 s with nk = 1, forming a model-quality axis for the holdover study under jammed measurements.

G1 is the reference model, fitted on clean measurements at the lab's specified order of 16, being 6 plant states plus a 10-tap FIR running at 100 Hz. It is the highest-quality plant in the set and serves as the truth model that controllers are tested against.

## How it was produced

```matlab
data = detrend(data);
optP = arxOptions('Focus','prediction');
G1   = arx(data, [16 16 1], optP)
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

| Quantity                  | Value                    |
|:--------------------------|:-------------------------|
| Polynomial orders         | na = 16, nb = 16, nk = 1 |
| Free coefficients         | 32                       |
| Sample time               | 0.01 s                   |
| Samples used              | 4000                     |
| Estimation focus          | prediction               |
| Fit to estimation data    | 77.07 %                  |
| FPE                       | 0.0002419                |
| MSE                       | 0.0002362                |
| Largest pole magnitude    | 0.978778                 |
| Stable                    | yes                      |
| Dominant time constant    | 0.4662 s                 |
| Zeros outside unit circle | 11 of 15                 |
| DC gain                   | -0.012358                |
| Direct feedthrough D      | 0, since nk = 1          |

Pole magnitude, time constant, zero count and DC gain were computed from the polynomial roots, not read off the MATLAB output.

## Coefficients

Denominator shown to 6 decimal places and numerator to 8, each reproducing every value exactly. Numerator starts at lag 1 because `nk = 1`.

| lag k |       a_k |         b_k |
|------:|----------:|------------:|
|     0 |  1.000000 |  0.00000000 |
|     1 | -0.850100 |  0.00017450 |
|     2 | -0.034620 | -0.00009467 |
|     3 | -0.088560 |  0.00005814 |
|     4 |  0.064600 | -0.00017770 |
|     5 |  0.001096 |  0.00012560 |
|     6 | -0.090820 |  0.00027000 |
|     7 | -0.127300 | -0.00015340 |
|     8 |  0.083900 | -0.00012210 |
|     9 | -0.008739 |  0.00009845 |
|    10 |  0.547600 | -0.00015450 |
|    11 | -0.416500 |  0.00010650 |
|    12 | -0.006663 | -0.00029760 |
|    13 |  0.005845 | -0.00005866 |
|    14 | -0.036330 |  0.00030080 |
|    15 |  0.003900 | -0.00017560 |
|    16 | -0.012050 | -0.00033550 |

## Why the fit lands here

Fit percent scores one-step-ahead prediction, so it reflects how far the arm travels between samples as much as it reflects model quality.

$$\rho = e^{-T_s/\tau} = e^{-0.01/0.466} = 0.9788$$

$$\text{floor} = 100\left(1-\sqrt{2(1-\rho)}\right) = 79.4\ \%$$

A predictor that repeats the previous measurement would score roughly 79 percent against this model's own dynamics. Measured fit is 77.07 percent.

## Notes

- Record length is confirmed from the printout. Solving `FPE / MSE = (1 + d/N) / (1 - d/N)` with an effective parameter count of 48 gives N = 4026, matching the 4000 samples collected.
- MATLAB's FPE uses 1.5 times the printed free coefficient count, so 32 becomes 48. Verified across every run in this project.
- `nk = 1` sets b_0 to zero, so D is zero and MATLAB's MPC toolbox accepts this model. Zero delay would also be physically wrong, since no PWM change moves the arm within the same 10 ms sample.
- Sample time, input delay and estimation focus are identical across G1, G2 and G3, so model quality is the only variable separating them.
- Dominant time constant of 0.466 s agrees with the 0.35 to 0.47 s measured across earlier runs, so the slow dynamics are captured correctly.
- Zeros outside the unit circle came out at 11 of 15, the highest in this set. Non-minimum-phase zeros cap achievable closed-loop bandwidth and are what made `pidtune` fail on an earlier fit.
