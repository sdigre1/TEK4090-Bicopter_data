# LQG versus MPC holdover comparison

This folder contains the closed-loop comparison experiment for the project:

- `run_comparison.m` runs the selected models, controllers, jamming
  configuration, and random seeds.
- `simulate_closed_loop.m` runs one simulation with a shared ARX1 reference
  plant and returns tracking, estimation, control, and failure data.
- `calculate_holdover_time.m` calculates the holdover metric from that
  simulation.
- `create_lqg.m` creates the LQR feedback and reference gain used by the LQG
  controller.

The comparison reuses `Kalman_Filter_Predictor.m` from
[`4_Kalman_Filter/`](../4_Kalman_Filter/) and `create_mpc.m` from
[`5_MPC_Controller/`](../5_MPC_Controller/); those shared implementations are
not copied here.

## Run the experiment

In MATLAB, set the current folder to this directory and run:

```matlab
run_comparison
```

By default, the script runs with jamming enabled at 5 seconds and one seed.
For a stochastic comparison, edit the experiment settings near the top of
`run_comparison.m` to repeat the run across more seeds:

```matlab
seeds = 1:30;
```

The outage starts at `jam_start` and continues to the end of the 20-second
simulation. Run multiple seeds for a stochastic comparison. The script writes
the per-run table to `Results/jamming_comparison.csv` and the table plus
simulation data to `Results/jamming_comparison.mat`. To run nominal tests
without jamming instead, set `run_jamming = false`; those runs report
`"No jamming"` and `NaN` holdover time.

## What is being compared

The `LQG` controller is an LQR state-feedback controller driven by a Kalman
filter estimate. The `MPC` controller uses the same Kalman predictor and
receding-horizon MPC control. Both use the same ARX1 reference plant,
measurement availability schedule, and random seed for each paired run. The
selected `ARX1`, `ARX2`, or `ARX3` model is used by the controller and estimator,
while ARX1 remains the simulated plant.

The reported `Holdover_time_s` is the elapsed time from the first unavailable
measurement to the first sample during the outage with an angle-limit,
input-limit, or numerical violation. `calculate_holdover_time.m` returns
`"Failed before jamming"` if a failure occurs before the outage, and
`"No failure observed"` if the simulation ends before a failure. The latter is
a lower bound, not a measured failure time. Since the default outage begins at
5 seconds and the simulation ends at 20 seconds, the maximum observable
holdover interval is 15 seconds.

## Interpreting results and limitations

- `run_jamming` must remain enabled for holdover measurements.
- The current outage has no end-time setting; measurements remain unavailable
  through the end of the run.
- Holdover is based on closed-loop operational limits, not an estimator-error
  or covariance threshold. Change the criterion deliberately if the research
  question requires an estimation-accuracy definition.
- The comparison includes process and sensor noise but does not vary
  identified-model parameter uncertainty.
- The results table contains individual runs. Summarize repeated seeds (for
  example, median and spread) before drawing conclusions; the plotted
  comparison uses only the first seed.
- The scripts require MATLAB's Control System, Model Predictive Control, and
  System Identification toolboxes.

Record controller tuning, model assumptions, seed range, and any changed
failure criterion alongside any published results.
