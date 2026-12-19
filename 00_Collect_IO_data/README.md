# Step 0: Collect I/O data

Raw open-loop runs from the rig. Never edit these files: a new run gets a new file.

**New runs: `Collect_IO_data.m`.** Set `zero_level` (must equal the Zero-level
in the deployed `Bicopter_OpenLoop.slx`), `u_amp`, the IP and the battery
voltage, then press Run once per part: `run_part = "spin"` (15 s spin-up
check: does each motor still turn at PWM zero_level - u_amp?), then `"id"`,
then `"val"`. Each run is saved here at once; the `.mat` records the amplitude
and zero level in `meta`. After `"val"` the previous models are copied to
`01_ARX_identification/archive/`, and step 1 (`data_source = "file"`) uses the
newest ID and VAL runs.

Rig: the model that is deployed is the copy in
`C:\BICOPTER - TEK4090\Bicopter_Hardware_Experiments\Bicopter_OpenLoop.slx`
(outside this repo). From 19 Dec its Zero-level is 90 (was 80). Battery: 2 x
INR18650H in series (2600 mAh, 3.6 V each), 7.2 V nominal, 8.4 V full. Thrust
per PWM falls as the battery drains, so note `battery_V` before each run and
do the ID and VAL runs back to back on the same charge.

| Run | Used for | Recorded | Samples | Input |
|---|---|---|---|---|
| `openloop_ID_20261218_193336` | Identification of ARX1-ARX3 | 18 Dec 2026, 19:33 | 4000 (40 s) | RBS ±7, seed 1 |
| `openloop_VAL_20261218_193418` | Validation | 18 Dec 2026, 19:34 | 4000 (40 s) | RBS ±7, seed 2 |

Both runs: Ts = 0.01 s, `Bicopter_OpenLoop.slx` deployed over WiFi, motor PWMs
80+u and 80-u, RBS band 0-1.67 Hz. The logged angle is asin(acc/9.807) from the
accelerometer, through the 10-tap moving average inside the Simulink model.
Recorded with `01_ARX_identification/Run_Bicopter_ARX_Models.mlx`
(`data_source = "hardware"`). Zero level 80.

CSV columns: `k` sample index, `t_s` time [s], `u` input [PWM counts around the
zero level], `y_rad` angle [rad], `en` = 1 when a new input sample arrived
(motors off when 0). The `.mat` files hold the same run.

Notes: in the ID run the arm drifted from about 0.28 to 0.16 rad.
Battery charge and anything else unusual: fill in.

`Vizualising_openloopTest.m` (and the `.ipynb` notebook) plot every
`openloop_*.csv` in this folder.
