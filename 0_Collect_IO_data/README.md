# Step 0: Collect I/O data

Raw open-loop runs from the rig. Never edit these files: a new run gets a new file.

| Run | Used for | Recorded | Samples | Input |
|---|---|---|---|---|
| `openloop_ID_20261218_193336` | Identification of ARX1-ARX3 | 18 Dec 2026, 19:33 | 4000 (40 s) | RBS ±7, seed 1 |
| `openloop_VAL_20261218_193418` | Validation | 18 Dec 2026, 19:34 | 4000 (40 s) | RBS ±7, seed 2 |

Both runs: Ts = 0.01 s, `Bicopter_OpenLoop.slx` deployed over WiFi, motor PWMs
80+u and 80-u, RBS band 0-1.67 Hz. The logged angle is asin(acc/9.807) from the
accelerometer, through the 10-tap moving average inside the Simulink model.
Recorded with `1_ARX_identification/Run_Bicopter_ARX_Models.mlx`
(`data_source = "hardware"`).

CSV columns: `k` sample index, `t_s` time [s], `u` input [PWM counts around the
zero level], `y_rad` angle [rad], `en` = 1 when a new input sample arrived
(motors off when 0). The `.mat` files hold the same run.

Notes: in the ID run the arm drifted from about 0.28 to 0.16 rad.
Battery charge and anything else unusual: fill in.

`Vizualising_openloopTest.m` (and the `.ipynb` notebook) plot every
`openloop_*.csv` in this folder.
