# ARX identification run, test 1
| Samples `dur`        | 2000          | set in Task 3                              |
| Sample time `ts`     | 0.01 s        | 100 Hz                                     |
| Record length        | 20.00 s       | `dur` x `ts`                               |
| Fit to estimation data    | 77.33 %                  |



Open-loop system identification on the bicopter rig, single run retained. Model fitted with `arx(data,[16 16 0])`.

## Input data

Excitation generated in `Run_Bicopter_Experiments.mlx`, Task 3.

```matlab
dur=2000; % number of data points
Input = idinput(dur, 'rbs', [0 1/30], [-7 7]);
```

| Parameter            | Value         | Notes                                      |
|:---------------------|:--------------|:-------------------------------------------|
| Samples `dur`        | 2000          | set in Task 3                              |
| Sample time `ts`     | 0.01 s        | 100 Hz                                     |
| Record length        | 20.00 s       | `dur` x `ts`                               |
| Signal type          | `rbs`         | random binary, two levels only             |
| Frequency band       | `[0 1/30]`    | fraction of Nyquist                        |
| Nyquist frequency    | 50.0 Hz       | 1 / (2 x `ts`)                             |
| Excitation bandwidth | 0 to 1.667 Hz | 10.47 rad/s                                |
| Amplitude range      | `[-7 7]`      | PWM counts around the zero level           |
| Zero level           | 80            | 31.4 % duty, Simulink `Bicopter` subsystem |
| Resulting PWM range  | 73 to 87      | 28.6 % to 34.1 % duty                      |
| Output saturation    | 0 to 255      | `uint8`, hard clamp                        |

## Model summary

| Quantity                  | Value                    |
|:--------------------------|:-------------------------|
| Polynomial orders         | na = 16, nb = 16, nk = 0 |
| Free coefficients         | 32                       |
| Sample time               | 0.01 s                   |
| Samples used              | 2000                     |
| Record length             | 20.00 s                  |
| Fit to estimation data    | 77.33 %                  |
| FPE                       | 0.0002246                |
| MSE                       | 0.0002140                |
| Largest pole magnitude    | 0.9677                   |
| Stable                    | yes                      |
| Zeros outside unit circle | 5 of 15                  |

Largest pole magnitude, stability and the zero count were computed from the polynomial roots, not read off the MATLAB output.

## Model coefficients

Denominator shown to 6 decimal places and numerator to 9, each reproducing every stored value exactly. Lag 16 exists in `A(z)` only.

| lag k |       a_k |          b_k |
|------:|----------:|-------------:|
|     0 |  1.000000 |  0.000273600 |
|     1 | -0.831700 | -0.000500200 |
|     2 | -0.115200 |  0.000461000 |
|     3 | -0.039790 | -0.000219800 |
|     4 |  0.009008 | -0.000038990 |
|     5 | -0.038280 | -0.000070260 |
|     6 |  0.020000 |  0.000639900 |
|     7 | -0.063560 | -0.000187100 |
|     8 |  0.034160 | -0.000399700 |
|     9 |  0.037660 | -0.000178700 |
|    10 |  0.500700 |  0.000018430 |
|    11 | -0.422900 | -0.000038750 |
|    12 | -0.058880 |  0.000213900 |
|    13 | -0.009939 | -0.000100300 |
|    14 |  0.006681 | -0.000191400 |
|    15 | -0.015830 | -0.000086590 |
|    16 |  0.030350 |              |
