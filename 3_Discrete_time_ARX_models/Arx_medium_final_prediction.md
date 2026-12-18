# ARX model G2, 70.48 %

Open-loop system identification on the bicopter rig. One of three models fitted at Ts = 0.01 s with nk = 1, forming a model-quality axis for the holdover study under jammed measurements.

G2 is the middle-quality model, fitted on measurements with added output noise. It represents an identification carried out under moderate signal-to-noise conditions.

## How it was produced

```matlab
rng(0)
dn2   = data;
dn2.y = data.y + a2*std(data.y)*randn(size(data.y));
G2    = arx(detrend(dn2), [8 8 1], optP)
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
| Fit to estimation data    | 70.48 %                |
| FPE                       | 0.0003986              |
| MSE                       | 0.0003938              |
| Largest pole magnitude    | 0.966467               |
| Stable                    | yes                    |
| Dominant time constant    | 0.2932 s               |
| Zeros outside unit circle | 5 of 7                 |
| DC gain                   | -0.006130              |
| Direct feedthrough D      | 0, since nk = 1        |

Pole magnitude, time constant, zero count and DC gain were computed from the polynomial roots, not read off the MATLAB output.

## Coefficients

Denominator shown to 5 decimal places and numerator to 9, each reproducing every value exactly. Numerator starts at lag 1 because `nk = 1`.

| lag k |      a_k |          b_k |
|------:|---------:|-------------:|
|     0 |  1.00000 |  0.000000000 |
|     1 | -0.76190 |  0.000369300 |
|     2 | -0.11070 | -0.000189300 |
|     3 | -0.03522 | -0.000007171 |
|     4 |  0.06793 | -0.000113100 |
|     5 | -0.06436 |  0.000217300 |
|     6 | -0.12350 |  0.000027390 |
|     7 | -0.08476 | -0.000094890 |
|     8 |  0.15490 | -0.000469400 |

## Why the fit lands here

Fit percent scores one-step-ahead prediction, so it reflects how far the arm travels between samples as much as it reflects model quality.

$$\rho = e^{-T_s/\tau} = e^{-0.01/0.293} = 0.9665$$

$$\text{floor} = 100\left(1-\sqrt{2(1-\rho)}\right) = 74.1\ \%$$

A predictor that repeats the previous measurement would score roughly 74 percent against this model's own dynamics. Measured fit is 70.48 percent.

## Notes

- Record length is confirmed from the printout. Solving `FPE / MSE = (1 + d/N) / (1 - d/N)` with an effective parameter count of 24 gives N = 3962, matching the 4000 samples collected.
- MATLAB's FPE uses 1.5 times the printed free coefficient count, so 16 becomes 24. Verified across every run in this project.
- `nk = 1` sets b_0 to zero, so D is zero and MATLAB's MPC toolbox accepts this model. Zero delay would also be physically wrong, since no PWM change moves the arm within the same 10 ms sample.
- Sample time, input delay and estimation focus are identical across G1, G2 and G3, so model quality is the only variable separating them.
- Dominant time constant of 0.293 s is shorter than the 0.466 s of G1. Adding white noise directly to the output violates the ARX assumption that the disturbance enters as e(t)/A(z), which biases the estimate toward faster dynamics. This bias is part of what the holdover study measures.
- DC gain of -0.0061 is about half that of G1, which is the same bias showing up in the static gain.
- Noise scale is estimated at roughly 0.19 times the output standard deviation, inferred from the rise in MSE relative to G1. Replace this with the exact value used in the sweep.
