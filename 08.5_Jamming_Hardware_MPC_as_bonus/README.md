# Bonus: MPC with the angle jammed on the rig, solved on the PC

The board cannot solve the MPC itself (Nano 33 IoT), so here the PC does it
over WiFi every 10 ms. Separate from `08.5_Jamming_Hardware/` (the LQG rig
test), which is not affected.

How it works:
- The board (`Bicopter_MPC_pc.slx`) sends [angle, u applied, samples since
  the last packet, packet status] every 10 ms and applies the last u it got
  from the PC.
- `run_hw_mpc_test.m` runs the Kalman filter (`noise_settings("rig")`) and the
  MPC of the simulation (`create_mpc.m`) on the PC. It computes u for the next
  sample from the newest angle and the filter's one-step prediction, and sends
  it as one single.
- A late reply means the board keeps the old u for another sample. The board
  reports which u it applied, so the filter always uses the true input. The
  script counts on-time and late replies and the MPC solve time.
- Motors stop after 0.2 s (20 samples) without a packet: end of run, crash or
  lost WiFi.
- Jam: after `jam_start` the PC's filter stops using the angle and only
  predicts. The angle is still logged (the truth).
- If many replies are late, set `N_hold = 2` (or 5): the MPC then decides
  every 20 ms (50 ms) with the model lifted to that period (A^N, sum A^i B,
  exact for an input held N samples), and the board holds each u that long.
  The filter stays on the 10 ms grid.

## Changes in Bicopter_MPC_pc.slx compared with Bicopter_ClosedLoop_SS.slx

1. Subsystem `Bicopter`: `Zero-level` 80 -> 90.
2. Removed the `Sum` (setpoint - angle) and the `Discrete State-Space` `Ci`.
   The value received over TCP is now u itself: `Enabled Subsystem` (holds the
   last value) -> `u limit` (Saturation +-15) -> `Bicopter` input u and log.
3. Packet timeout instead of the per-sample motor enable: `Reset on packet`
   (Switch), `Plus one` (Bias 1), `Count limit` (Saturation 0..1000),
   `Count delay` (Unit Delay, starts at 1000 so the motors stay off until the
   first packet) count the samples since the last packet; `Motors on`
   (count < `Timeout samples` = 20) -> `To uint8` -> the enable input of
   `Bicopter`. In the original, any sample without a new packet switched the
   motors off.
4. TCP log `Mux`: [angle, u applied, samples since packet, status].

Built as a file only, not yet opened in Simulink (20 Dec). It still has the
tutorial's WiFi network: set your SSID, password and COM port in
Configuration Parameters (the .slx then stores the password).

## Running

0. Repo path too long for the Simulink build (Windows 260 characters): first run
   `Simulink.fileGenControl('set','CacheFolder','C:\sl_build','CodeGenFolder','C:\sl_build','createDir',true)`
   in the Command Window (once per MATLAB session).
1. Open `Bicopter_MPC_pc.slx`, set WiFi and COM port, Build, Deploy & Start
   (USB). Unplug USB, battery on, read the IP in the Diagnostic Viewer. One
   build serves all three models, because the model lives on the PC.
2. `run_hw_mpc_test.m`: set the IP, `model_name`, `run_jam = false` first,
   then `true`, same seed. Keep clear of the propellers.
3. Check the "Replies" line. Mostly on time: keep `N_hold = 1`. Many late:
   try `N_hold = 2`.
4. Repeat 2 for ARX2 and ARX3 (no rebuild needed).
