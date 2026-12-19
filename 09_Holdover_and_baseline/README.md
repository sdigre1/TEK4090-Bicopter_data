# Step 8: Model-based holdover and a baseline estimator

Model-based holdover: `4_Kalman_Filter_LQG/Kalman_Filter_Predictor.m`
propagates the state and covariance without a correction while
`measurement_available` is false.

Missing: a baseline estimator to compare against, for example holding the last
valid measurement. Run it on the same plant, noise realisation and jam schedule
as the Kalman predictor, so that only the estimator differs.
