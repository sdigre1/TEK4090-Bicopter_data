function mpcobj = create_mpc(A, B, C, D, Ts)


% Check direct feedthrough

assert(all(D(:) == 0), ...
    'MPC requires no direct feedthrough from the control input.');

% Create discrete-time state-space model
sys = ss(A, B, C, D, Ts);

% Prediction and control horizons
Np = 50;
Nc = 10;

% Create MPC controller. mpc() prints "Weights ... is empty, assuming default"
% before the weights below are set; those defaults are never used.
oldVerbosity = mpcverbosity('off');
restoreVerbosity = onCleanup(@() mpcverbosity(oldVerbosity)); %#ok<NASGU>
mpcobj = mpc(sys, Ts, Np, Nc);

% Cost function weights
mpcobj.Weights.OutputVariables = 5;
mpcobj.Weights.ManipulatedVariables = 0;
mpcobj.Weights.ManipulatedVariablesRate = 0.3;   % from tune_mpc.m (20 Dec, rig noise, +-5 deg step reference, run_261220_004800; same as at +-6): best tracking with no input-bound contact

% Input constraints
mpcobj.MV.Min = -15; % identified range (+-15 PWM, 19 Dec runs); was -7
mpcobj.MV.Max = 15;

% Output constraints (temporary, radians)
mpcobj.OV.Min = -0.3;
mpcobj.OV.Max = 0.3;

% Disable additional output disturbance model
setoutdist(mpcobj, 'model', tf(0));

% Use external Kalman filter
setEstimator(mpcobj, 'custom');

end