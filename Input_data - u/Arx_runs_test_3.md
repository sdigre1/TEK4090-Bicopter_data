# ARX model G68 at Ts = 0.02 s

Open-loop system identification on the bicopter rig, fitted at a decimated sample rate of 0.02 s. Hardware sampled at 0.01 s throughout and was not modified.

## How it was produced

```matlab
data = detrend(data);
d2   = detrend(iddata(data.y(1:2:end), data.u(1:2:end), 0.02));
G68  = arx(d2, [5 5 1])
```

Decimation keeps every second sample of the original record and multiplies `Ts` by 2. No new experiment was run.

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
| Decimation factor        | 2                                    | every 2th sample kept                |
| Samples after decimation | 2000                                 | Ts = 0.02 s                          |

## Model summary

| Quantity                  | Value                  |
|:--------------------------|:-----------------------|
| Polynomial orders         | na = 5, nb = 5, nk = 1 |
| Free coefficients         | 10                     |
| Sample time               | 0.02 s                 |
| Samples used              | 2000                   |
| Fit to estimation data    | 66.28 %                |
| FPE                       | 0.0005178              |
| MSE                       | 0.0005100              |
| Largest pole magnitude    | 0.835336               |
| Stable                    | yes                    |
| Dominant time constant    | 0.1112 s               |
| Zeros outside unit circle | 4 of 4                 |
| DC gain                   | -0.005561              |
| Direct feedthrough D      | 0, since nk = 1        |

Pole magnitude, time constant, zero count and DC gain were computed from the polynomial roots, not read off the MATLAB output.

## Coefficients

Denominator shown to 4 decimal places and numerator to 7, each reproducing every value exactly. Numerator starts at lag 1 because `nk = 1`.

| lag k |     a_k |        b_k |
|------:|--------:|-----------:|
|     0 |  1.0000 |  0.0000000 |
|     1 | -0.7574 |  0.0003096 |
|     2 | -0.0446 | -0.0000784 |
|     3 | -0.2714 |  0.0002551 |
|     4 | -0.1168 | -0.0001123 |
|     5 |  0.2766 | -0.0008545 |

## Why the fit lands here

Fit percent scores one-step-ahead prediction, so it depends on how far the arm travels between samples rather than on model quality alone.

$$\rho = e^{-T_s/\tau} = e^{-0.02/0.111} = 0.8353$$

$$\text{floor} = 100\left(1 - \sqrt{2(1-\rho)}\right) = 42.6\ \%$$

A predictor that simply repeats the previous measurement scores about 43 percent on this data. Measured fit of 66.28 percent sits above that, and the difference is what the model contributes.

## Notes

- Record length is confirmed from the printout. Solving `FPE / MSE = (1 + d/N) / (1 - d/N)` with an effective parameter count of 15 gives N = 1977, matching the 2000 samples left after decimating by 2.
- MATLAB's FPE uses 1.5 times the printed free coefficient count, so 10 becomes 15. Verified across every run in this project.
- Order 5 sits below the principled choice at this rate. The 10-tap FIR spans ceil(10/2) = 5 samples at 0.02 s, which with 6 plant states suggests na = 11. Under-modelling shows up in the short time constant and the zero count below.
- `nk = 1` keeps D at zero in the state-space realization, which MATLAB's MPC toolbox requires.
- Hardware sample time stays at 0.01 s. Decimation happens in MATLAB only, so the controller rate is unaffected.
