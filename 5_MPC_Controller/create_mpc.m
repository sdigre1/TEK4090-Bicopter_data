function mpcobj = create_mpc(A, B, C, D, Ts)


% Check direct feedthrough

assert(all(D(:) == 0), ...
    'MPC requires no direct feedthrough from the control input.');

% Create discrete-time state-space model
sys = ss(A, B, C, D, Ts);

% Prediction and control horizons
Np = 50;
Nc = 10;

% Create MPC controller
mpcobj = mpc(sys, Ts, Np, Nc);

% Cost function weights
mpcobj.Weights.OutputVariables = 5;
mpcobj.Weights.ManipulatedVariables = 0;
mpcobj.Weights.ManipulatedVariablesRate = 0.1;

% Input constraints
mpcobj.MV.Min = -7; % -1 initially
mpcobj.MV.Max = 7; % 1 initially

% Output constraints (temporary, radians)
mpcobj.OV.Min = deg2rad(-30);
mpcobj.OV.Max = deg2rad(30);

% Disable additional output disturbance model
setoutdist(mpcobj, 'model', tf(0));

% Use external Kalman filter
setEstimator(mpcobj, 'custom');

end