# BiCopter work process

This guide follows the team's 12-step project plan. It explains the purpose of
each step and the evidence currently available in the repository so teammates
can distinguish completed work from planned work.

## Status key

- **In repository:** relevant code or documentation is present.
- **Partial:** a component or example exists, but the full project step is not
  reproducible or integrated.
- **To do:** no implementation or supporting evidence is currently included.

## 1. Collect I/O data

**Status: Partial.** Collect the actuator input `u` and measured output `y`
from the same experiment, with timestamps or a clearly documented sample
period. Keep the original data unchanged. Record the rig setup, units,
excitation, sample rate, run date, and any unusual events so each model can be
traced back to its source.

Store excitation data in `data/input_u/` and measurement records separately
(for example, in `data/measurements/`). The current `data/input_u/test.csv`
contains only the text `test`; it is a placeholder, not experiment data. The
identification notes refer to `Run_Bicopter_Experiments.mlx` and
`Bicopter_OpenLoop.slx`, but neither file nor the raw measured I/O records is
currently included.

## 2. System identification - ARX

**Status: Documented, not fully reproducible.** Use paired input/output
measurements to estimate an ARX model. The existing notes document detrending,
sample time, ARX orders, fit, error metrics, and coefficients for selected
runs. Start with the relevant report in
[`3_Discrete_time_ARX_models/`](../3_Discrete_time_ARX_models/):

- [`Arx_runs_test_1.md`](../3_Discrete_time_ARX_models/Arx_runs_test_1.md)
- [`Arx_runs_test_2.md`](../3_Discrete_time_ARX_models/Arx_runs_test_2.md)
- [`Arx_runs_test_3.md`](../3_Discrete_time_ARX_models/Arx_runs_test_3.md)

The raw runs and script that generated the models are not present, so the
estimates cannot yet be independently regenerated from this repository.

## 3. Generate models with different identification qualities

**Status: Partially documented.** The project uses models of different
identification quality to study how model quality affects estimation and
control. Preserve the experiment, sample time, preprocessing, and validation
method when comparing models; state explicitly which factor was changed to
create each quality level.

The existing notes describe changes in measurement noise and model order, and
some reports use different decimated sample rates. Those differences can
confound a quality comparison. Document them rather than attributing every
performance difference to identification quality alone.

## 4. Name and compare ARX1, ARX2, and ARX3

**Status: In repository.** The available reports associate the models with
high, medium, and low fit quality:

| Model | Intended role | Report |
|---|---|---|
| `ARX1` | Higher-quality/reference model | [`Arx_highest_final_prediction.md`](../3_Discrete_time_ARX_models/Arx_highest_final_prediction.md) |
| `ARX2` | Medium-quality model | [`Arx_medium_final_prediction.md`](../3_Discrete_time_ARX_models/Arx_medium_final_prediction.md) |
| `ARX3` | Lower-quality model | [`Arx_lowest_final_prediction.md`](../3_Discrete_time_ARX_models/Arx_lowest_final_prediction.md) |

The corresponding MATLAB files are in `models/identified/`. Use the report
alongside each model: fit alone is not enough to establish that two models are
comparable, especially when sample times, orders, or noise conditions differ.

## 5. Convert ARX models to state space

**Status: Partial.** The filter and controller scripts expect each model to
provide discrete-time state-space matrices `A`, `B`, `C`, `D`, and sample time
`Ts`. For example, `create_mpc.m` constructs a MATLAB state-space system from
these values before creating the controller.

The `.mat` files in `models/identified/` are the state-space artifacts used by
the current simulations. The script that converts each estimated ARX model to
those artifacts is not included. Add that conversion/export step and record
the source ARX model, conversion method, sample time, and any realization
choices to make this stage reproducible.

## 6. Parameter estimation

**Status: Not separately documented.** The project plan lists this as its own
step, but the current files do not define whether it means estimating the ARX
coefficients, deriving state-space matrices, or tuning estimator/controller
parameters. ARX coefficients are reported in the identification notes; the
Kalman `Q` and `R` values and MPC weights/horizons are set directly in the
simulation scripts, without a separate estimation or calibration procedure.

Document which parameters this step covers, their units, how they were
estimated or selected, and the data used. Keep fitted parameters separate
from manually tuned values.

## 7. Implement the Kalman filter (LQG estimator)

**Status: Partial.** `4_Kalman_Filter/Kalman_Filter_Predictor.m` implements a
discrete-time Kalman prediction and measurement-correction step. When a
measurement is unavailable, it propagates the state and covariance without
the correction. `Test_Kalman_Filter.m` demonstrates this with a simulated
measurement outage from 5 to 9 seconds and fixed `Q` and `R` values.

This provides the Kalman estimator component. In the strict control-theory
sense, LQG combines a Kalman filter with an LQR controller; the current closed
loop uses MPC, and no separate LQR implementation is present. Describe the
current setup as Kalman-filter-based MPC unless an LQR controller is added.

## 8. Implement the MPC controller

**Status: In repository.** `5_MPC_Controller/create_mpc.m` creates the MPC
controller from a discrete state-space model. It currently sets a prediction
horizon of 50, a control horizon of 10, input bounds of `-7` to `7`, and output
bounds of `-30` to `30` degrees (stored in radians). It also configures the
weights and custom estimator.

Record any changes to the horizons, constraints, or weights with the test
results that motivated them.

## 9. Validate closed-loop performance without attacks

**Status: In repository.** `5_MPC_Controller/validate_closed_loop.m` performs
nominal closed-loop validation without measurement jamming. It uses `ARX1` as
the reference plant and reports tracking and estimation errors, control
effort, constraint violations, and MPC solver failures. It also saves run
data and a results table.

For fair comparisons, hold the reference plant, initial conditions, reference
signal, noise assumptions, and performance metrics constant while changing
the controller model. Record the model and tuning configuration with each
result.

## 10. Implement jamming

**Status: Partial.** The Kalman filter demonstration has a measurement-outage
interval, but the nominal MPC validation does not include jamming and
`test_mpc_kalman.m` marks measurements as always available. Extend the
closed-loop test so the sensor/measurement availability changes during a
defined jamming interval, while retaining the true plant output for scoring.
Document the assumed effect of jamming and use the same outage schedule when
comparing estimators.

## 11. Implement model-based holdover and a baseline estimator

**Status: Partial.** The Kalman predictor already continues to propagate its
state when measurements are unavailable, which is a building block for
model-based holdover. The repository does not yet include a closed-loop
holdover comparison or a baseline estimator.

Define the baseline explicitly before comparing it with the model-based
estimator. Specify what information it is allowed to use during an outage and
apply both estimators to the same plant, noise realization, and jamming
interval. Keep controller behavior and estimator behavior distinguishable in
the results.

## 12. Calculate holdover time and propagate model uncertainty

**Status: Partial.** The Kalman code propagates state covariance `P` using the
selected process covariance `Q`, and the filter demo plots output uncertainty.
The repository does not calculate a holdover-time result, and this covariance
propagation does not by itself represent uncertainty in the identified model
parameters.

Before calculating holdover time, define an operational failure criterion,
such as an error or uncertainty limit. Measure the elapsed time from the
start of jamming until that criterion is reached, and report it for both the
model-based estimator and baseline across `ARX1`, `ARX2`, and `ARX3`. To
propagate model uncertainty, include uncertainty in the identified dynamics
(for example, through parameter covariance or a documented ensemble of
models), not only state/process uncertainty. Record assumptions and repeat
stochastic tests with multiple seeds where appropriate.

## Reproducibility checklist

For each new experiment or result, include:

- The raw input/output data and an unambiguous run identifier.
- The preprocessing, model orders, sample time, and exact model artifact.
- The source and selection method for estimated and tuned parameters.
- The plant, controller, estimator, noise, and jamming configuration.
- Performance metrics, holdover criterion, plots/tables, and a short
  interpretation.

Run MATLAB scripts from their respective folders as described in the root
[`README.md`](../README.md). MATLAB `.asv` files are editor autosave backups
and are excluded from version control.
