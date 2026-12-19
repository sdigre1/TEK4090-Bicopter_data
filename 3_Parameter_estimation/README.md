# Step 3: Parameter estimation

Not defined yet. Decide what this step covers before adding code. Two readings:

- **Uncertainty of the identified parameters:** the parameter covariance of
  ARX1 (`getcov`) and the ARX2/ARX3 ensembles in `1_ARX_identification/`. Step 9
  needs this to propagate model uncertainty.
- **Physical parameters:** J, b and tau_g in
  J*theta_dd = l*(T_R - T_L) - b*theta_d - tau_g(theta) + d(t),
  estimated from ARX1 or from the step 0 data. Only needed if the paper uses
  the physical model.
