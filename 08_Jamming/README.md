# Step 8: Jamming

Jamming means the angle measurement is unavailable to the Kalman filter, which
then runs prediction only (the model-based holdover of step 9).

- `jamming_mask.m`: `avail = jamming_mask(t, jam_start, jam_end)` is false
  for `jam_start <= t < jam_end`. `jam_end = Inf` jams to the end of the run,
  `jam_start = Inf` means no jamming. Every script jams through this function.
- `Test_Kalman_Filter_Jam.m`: open-loop test of the Kalman filters of
  ARX1-ARX3 in a jam (5-9 s by default). Plant ARX1 with the rig noise from
  step 3 (`noise_settings.m`), known 0.2 Hz input, 50 noise runs. Reports the
  estimation error before, during (0.5, 1, 2, 4 s into the jam) and after the
  jam, and each filter's own sigma at the end of the jam. Writes
  `kalman_jam_summary.csv` and `figures/kalman_jam.pdf/png`. The same filters
  without jamming are checked in step 4 (`04_Kalman_Filter/Test_Kalman_Filter.m`).
- Closed loop: `07_CL_validation_no_jamming/simulate_closed_loop.m` uses
  `jamming_mask(t, jam_start, Inf)`, so a jam lasts until the end of the run.
  Turn it on with `run_jamming = true` in `run_comparison.m` (`jam_start = 5` s).

`run_jamming_comparison.m` runs the closed-loop comparison with the jam and an
unjammed twin per run (two holdover measures). Step 9
(`09_Holdover_and_baseline/run_baseline_comparison.m`) adds the baseline
estimator (hold the last valid measurement) on the same plant, noise and jam.

- `plot_paths.m`: for one seed (default 301), plots the reference path and the
  true angle of ARX1-ARX3 with LQG and MPC, unjammed and jammed from 5 s, plus
  the jammed filter's estimate. Simulates the 12 runs itself (about a minute)
  and saves `figures/paths_seed<seed>.png/.pdf`.
