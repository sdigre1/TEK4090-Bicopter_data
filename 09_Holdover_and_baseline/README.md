# Step 9: Model-based holdover and a baseline estimator

Model-based holdover: `04_Kalman_Filter/Kalman_Filter_Predictor.m`
propagates the state and covariance without a correction while
`measurement_available` is false.

Missing: a baseline estimator to compare against, for example holding the last
valid measurement. Run it on the same plant, noise realisation and jam schedule
as the Kalman predictor, so that only the estimator differs.
