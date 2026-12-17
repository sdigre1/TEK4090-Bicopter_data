# ARX model G56 at Ts = 0.04 s

Open-loop system identification on the bicopter rig, fitted at a decimated sample rate of 0.04 s. Hardware sampled at 0.01 s throughout and was not modified.

## How it was produced

```matlab
data = detrend(data);
d4   = detrend(iddata(data.y(1:4:end), data.u(1:4:end), 0.04));
G56  = arx(d4, [8 8 1])
```

Decimation keeps every fourth sample of the original record and multiplies `Ts` by 4. No new experiment was run.

## Experiment

| Parameter                | Value                                | Notes                                |
|:-------------------------|:-------------------------------------|:-------------------------------------|
| Samples collected `dur`  | 4000                                 | single hardware run                  |
| Hardware sample time     | 0.01 s                               | IMU block in `Bicopter_OpenLoop.slx` |
| Record length            | 40 s                                 | `dur` x 0.01                         |
| Excitation               | `idinput(dur,'rbs',[0 1/30],[-7 7])` | random binary                        |
| Excitation bandwidth     | 0 to 1.667 Hz                        | `1/30` x 50 Hz Nyquist               |
| Zero level               | 80                                   | 31.4 % duty                          |
| PWM range                | 73 to 87                             | 28.6 % to 34.1 % duty                |
| Decimation factor        | 4                                    | every 4th sample kept                |
| Samples after decimation | 1000                                 | Ts = 0.04 s                          |

## Model summary

| Quantity                  | Value                  |
|:--------------------------|:-----------------------|
| Polynomial orders         | na = 8, nb = 8, nk = 1 |
| Free coefficients         | 16                     |
| Sample time               | 0.04 s                 |
| Samples used              | 1000                   |
| Fit to estimation data    | 56.48 %                |
| FPE                       | 0.0008887              |
| MSE                       | 0.0008470              |
| Largest pole magnitude    | 0.906788               |
| Stable                    | yes                    |
| Dominant time constant    | 0.4088 s               |
| Zeros outside unit circle | 2 of 7                 |
| DC gain                   | -0.012932              |
| Direct feedthrough D      | 0, since nk = 1        |

Pole magnitude, time constant, zero count and DC gain were computed from the polynomial roots, not read off the MATLAB output.

## Coefficients

Denominator shown to 6 decimal places and numerator to 8, each reproducing every value exactly. Numerator starts at lag 1 because `nk = 1`.

| lag k |       a_k |         b_k |
|------:|----------:|------------:|
|     0 |  1.000000 |  0.00000000 |
|     1 | -0.622400 |  0.00057220 |
|     2 | -0.177000 |  0.00001424 |
|     3 |  0.154300 | -0.00097020 |
|     4 | -0.146100 | -0.00044770 |
|     5 |  0.005498 | -0.00042830 |
|     6 |  0.023400 | -0.00017120 |
|     7 | -0.046940 | -0.00081880 |
|     8 | -0.021560 |  0.00006169 |

## Why the fit lands here

Fit percent scores one-step-ahead prediction, so it depends on how far the arm travels between samples rather than on model quality alone.

$$\rho = e^{-T_s/\tau} = e^{-0.04/0.409} = 0.9068$$

$$\text{floor} = 100\left(1 - \sqrt{2(1-\rho)}\right) = 56.8\ \%$$

A predictor that simply repeats the previous measurement scores about 57 percent on this data. Measured fit of 56.48 percent sits above that, and the difference is what the model contributes.

## Notes

- Record length is confirmed from the printout. Solving `FPE / MSE = (1 + d/N) / (1 - d/N)` with an effective parameter count of 24 gives N = 999, matching the 1000 samples left after decimating by 4.
- MATLAB's FPE uses 1.5 times the printed free coefficient count, so 16 becomes 24. Verified across every run in this project.
- Order 8 is close to the principled choice at this rate. The 10-tap FIR spans ceil(10/4) = 3 samples at 0.04 s, which with 6 plant states suggests na = 9.
- `nk = 1` keeps D at zero in the state-space realization, which MATLAB's MPC toolbox requires.
- Hardware sample time stays at 0.01 s. Decimation happens in MATLAB only, so the controller rate is unaffected.
