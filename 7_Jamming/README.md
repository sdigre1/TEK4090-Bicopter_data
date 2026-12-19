# Step 7: Jamming

Jamming means the angle measurement is unavailable to the Kalman filter, which
then runs prediction only (see step 8).

Where it is implemented today:

- `6_CL_validation_no_jamming/simulate_closed_loop.m`:
  `measurement_available(t >= jam_start) = false`, so jamming lasts until the
  end of the run. Turn it on with `run_jamming = true` in `run_comparison.m`
  (`jam_start = 5` s).
- `4_Kalman_Filter_LQG/Test_Kalman_Filter.m` uses its own `jam_start` and
  `jam_end` window.

To do: one `jamming_mask(t, jam_start, jam_end)` function in this folder, used
by both, so the filter test and the closed-loop runs jam the same way.
