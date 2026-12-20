# Step 8.5: LQG with the angle jammed, on the rig

Only LQG runs on the rig. MPC needs a QP solve every 10 ms, too much for the
Nano 33 IoT (48 MHz Cortex-M0+, no FPU), and the rig protocol is batch (the
whole reference is sent first, the log comes back during the run), so MATLAB
cannot run MPC in the loop either. A bonus setup with a new two-way
protocol, where the PC solves the MPC every 10 ms, is in
`08.5_Jamming_Hardware_MPC_as_bonus/`.

Files:
- `make_hw_lqg.m`: controller matrices `HW` for one model (same K and Nbar as
  `create_lqg.m`, steady-state Kalman gain with `noise_settings("rig")`),
  saved as `hw_lqg_<model>.mat`. Run it before every build.
- `Bicopter_LQG_jam.slx`: copy of `Bicopter_ClosedLoop_SS.slx` (from
  `C:\BICOPTER - TEK4090\Bicopter_Hardware_Experiments`, left untouched)
  with the changes below. Built and checked as a file only, not yet opened in
  Simulink (20 Dec).
- `run_hw_lqg_test.m`: one rig run per press of Run; sends the reference
  (seeded +-5 deg steps, `reference_path.m`) with the jam coded in it
  (value r + 10 while jammed), logs, reconstructs the filter prediction
  offline, prints tracking, prediction error and constraint holdover, saves
  `runs/<model>_<jam|nojam>_s<seed>_<stamp>.mat/.csv/.png`.
- `_to_delete/`: an unedited copy, delete it.

## Changes in Bicopter_LQG_jam.slx compared with Bicopter_ClosedLoop_SS.slx

1. Subsystem `Bicopter`: `Zero-level` 80 -> 90 (the ID runs used 90).
2. Removed the `Sum` (setpoint - angle) and the `Discrete State-Space` `Ci`.
3. `Remove jam code` (Bias -10) and `Decode setpoint` (Switch, `u2 > 5`): the
   held setpoint value v gives r = v - 10 when v > 5, otherwise r = v.
4. `y0` (Constant `HW.y0`) and `y_dev` (Sum `+-`): FIR output minus y0.
5. `Jam switch` (Switch, control = setpoint value, `u2 > 5`): passes the
   filter's prediction y_hat while jammed, y_dev otherwise.
6. `Mux r y` [r; y_used] into `LQG_u` and `LQG_yhat`, two Discrete
   State-Space blocks with A = `HW.A`, B = `HW.B`, sample time 0.01, zero
   initial state. `LQG_u`: C = `HW.C(1,:)`, D = `HW.D(1,:)`. `LQG_yhat`:
   C = `HW.C(2,:)`, D = `[0 0]`. They hold the same states; two blocks are
   needed because one block with a non-zero D would make the
   y_hat -> switch -> block loop algebraic.
7. `u limit` (Saturation +-15) between `LQG_u` and `Bicopter`; the TCP log
   `Mux` gets u after the limit.
8. TCP log unchanged ([angle, u, setpoint value, en]): the logged setpoint
   value carries the jam code, `run_hw_lqg_test.m` decodes it.

The model still has the tutorial's WiFi network (Configuration Parameters >
Hardware Implementation > Target hardware resources > WiFi properties). Set
your own SSID and password there, as in `Bicopter_OpenLoop.slx`, and the COM
port. The .slx then stores the WiFi password: keep that in mind before
pushing it to GitHub.

## Running

0. Operating point (20 Dec): the battery moves the angle at u = 0 by several
   degrees (+5.5 deg on a fresh set), and the LQG has no integral action. So
   every run starts with 3 s at u = 0: 1.5 s to settle (sent value 30), then
   1.5 s where the board averages the angle (value 50) and uses that mean as
   y0 for the rest of the run. Blocks 160-178 in `Bicopter_LQG_jam.slx`
   ("Cal: u = 0", "Cal: LQG in = 0", "y sum", "n sum", "y0 select").
   `run_hw_lqg_test.m` stops with an error if the board runs an older build.
1. `make_hw_lqg.m` with `model_name = "ARX1"` (puts `HW` in the workspace and
   moves Simulink's build folder to `C:\sl_build`, because the repo path is too
   long for the build files).
2. Open `Bicopter_LQG_jam.slx`, set WiFi and COM port, Build, Deploy & Start
   (USB). Unplug USB, battery on, read the IP in the Diagnostic Viewer.
3. `run_hw_lqg_test.m` with that IP and `run_jam = false` (rig baseline),
   then `run_jam = true`, same seed. Keep clear of the propellers.
4. Repeat 1-3 for ARX2 and ARX3 (the board carries one controller at a time).
