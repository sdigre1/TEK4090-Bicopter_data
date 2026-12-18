# BiCopter

This repository records the data, models, and MATLAB work for the BiCopter
project. The workflow is organized from experimental inputs through model
identification, state estimation, and controller testing.

## Project workflow

The project proceeds from I/O data collection and ARX identification through
state estimation, MPC, nominal closed-loop validation, jamming tests, and
holdover evaluation. The full 12-step process, including which steps are
implemented or still planned, is in [`docs/workflow.md`](docs/workflow.md).

Quick navigation:

1. Collect synchronized input and output data in
   [`data/input_u/`](data/input_u/) and (when added) `data/measurements/`.
2. Identify ARX models and document the experiment in
   [`3_Discrete_time_ARX_models/`](3_Discrete_time_ARX_models/).
3. Compare the identification-quality variants `ARX1`, `ARX2`, and `ARX3` in
   [`models/identified/`](models/identified/).
4. Use the Kalman filter in [`4_Kalman_Filter/`](4_Kalman_Filter/) and the MPC
   scripts in [`5_MPC_Controller/`](5_MPC_Controller/) for controller tests.
5. Compare LQG and MPC holdover performance in
   [`6_LQG_vs_MPC_Holdover/`](6_LQG_vs_MPC_Holdover/). Its guide explains the
   outage settings, holdover metric, and result interpretation.

`data/input_u/test.csv` is currently only a placeholder, not an experiment
dataset.

## Folder guide

| Path | Contents |
|---|---|
| `data/input_u/` | Excitation/input data |
| `models/identified/` | Identified state-space models (`ARX1.mat`–`ARX3.mat`) |
| `3_Discrete_time_ARX_models/` | ARX experiment notes, model comparisons, and coefficients |
| `4_Kalman_Filter/` | Kalman filter function and filter simulation |
| `5_MPC_Controller/` | MPC setup, simulations, and closed-loop validation |
| `6_LQG_vs_MPC_Holdover/` | LQG-versus-MPC closed-loop comparison and holdover analysis |
| `docs/` | Project workflow and documentation |

## Running the MATLAB scripts

The scripts use paths relative to their folders. In MATLAB, make the relevant
script folder the current folder before running a script. The code uses
System Identification, Control System, and Model Predictive Control toolbox
functions.

## Adding data

- Keep raw measurements unchanged after committing them. Save processed data
  separately and describe how it was produced.
- Use descriptive names that sort well, such as
  `2026-12-16_step_input_run01.csv`.
- Record the date, setup, sample time, parameters, and anything unusual next
  to each experiment's data.
- Ask before committing files approaching GitHub's 50 MB warning or 100 MB
  hard limit; Git LFS may be appropriate.

## Working with the repository

First time only, clone the repository:

```bash
git clone https://github.com/sdigre1/TEK4030-Bicopter_data.git
```

Before working, fetch teammates' changes:

```bash
git pull
```

To share changes:

```bash
git add <files or folder>
git commit -m "Describe the experiment or analysis"
git push
```

If a push is rejected because someone else pushed first, run `git pull` and
then try `git push` again.
