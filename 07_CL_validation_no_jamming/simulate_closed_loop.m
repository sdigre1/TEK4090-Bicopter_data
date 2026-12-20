function sim = simulate_closed_loop(model_name, ...
    controller_type, jam_start, Seed, estimator)
% estimator (optional, step 9): what the Kalman filter does while jammed.
%   "predictor" (default) model-based holdover: predict with the model only
%                         (04_Kalman_Filter/Kalman_Filter_Predictor.m)
%   "hold"                baseline: feed the filter the last valid
%                         measurement as if it were new
% measurement_available always marks the jam itself, so the holdover
% functions see the same jam for both estimators.

if nargin < 5 || isempty(estimator)
    estimator = "predictor";
end
estimator = string(estimator);
assert(any(estimator == ["predictor" "hold"]), ...
    'estimator must be "predictor" or "hold".');

%% Random seed

rng(Seed);


%% Load identified model

root = fileparts(fileparts(mfilename('fullpath')));   % repo root

% model_name: a name in 01_ARX_identification (e.g. 'ARX1'), or a struct with
% A, B, C, D, Ts and name (e.g. one row of ARX_ladder.mat, step 10)
if isstruct(model_name)
    model = model_name;
    model_name = char(string(model.name));
else
    model = load(fullfile(root,'01_ARX_identification',[char(model_name) '.mat']));
end

A = model.A;
B = model.B;
C = model.C;
D = model.D;
Ts = model.Ts;

nx = size(A,1);


%% Load common reference plant

plant = load(fullfile(root,'01_ARX_identification','ARX1.mat'));

A_plant = plant.A;
B_plant = plant.B;
C_plant = plant.C;
D_plant = plant.D;

nx_plant = size(A_plant,1);


%% Verify model compatibility

assert(abs(Ts - plant.Ts) < 1e-9, ...
    'Plant and model must have the same sample time.');

assert(all(D(:) == 0) && all(D_plant(:) == 0), ...
    'The simulation assumes D = 0.');


%% Initialize states

x = zeros(nx_plant,1);

x_hat = zeros(nx,1);

P = eye(nx);


%% Kalman filter covariance matrices

% Measured rig noise (step 3, noise_settings.m), decided 19 Dec: the filter
% uses Q = sigma_d^2*B*B' with this model's own B and R = R_v.
NS = noise_settings();

Q = NS.Q_kf(B);

R = NS.R_kf;


%% Reference plant and sensor noise

% Input disturbance d ~ N(0,sigma_d^2) on the plant, x(k+1) = A x + B (u + d),
% and sensor noise v ~ N(0,R_v), as in tune_lqr and tune_mpc.
sigma_d = NS.sigma_d;

R_sensor = NS.R_v;


%% System constraints

theta_max = 0.3;       % Maximum angle [rad]

u_min = -15;   % identified range (+-15 PWM, 19 Dec runs)

u_max = 15;


%% Create controller

switch controller_type

    case 'MPC'

        % Keep the MPC toolbox quiet for this run (its "assuming default" notes
        % come from building the controller, before the tuned weights apply)
        oldVerbosity = mpcverbosity('off');
        restoreVerbosity = onCleanup(@() mpcverbosity(oldVerbosity)); %#ok<NASGU>

        mpcobj = create_mpc(A,B,C,D,Ts);

        mpcobj.MV.Min = u_min;
        mpcobj.MV.Max = u_max;

        mpcobj.OV.Min = -theta_max;
        mpcobj.OV.Max = theta_max;

        xmpc = mpcstate(mpcobj);


    case 'LQG'

        [K,Nbar] = create_lqg(A,B,C,D);


    otherwise

        error('Controller must be MPC or LQG.');

end


%% Simulation settings

Tsim = 20;

t = 0:Ts:Tsim;

N = length(t);


%% Reference signal

amplitude = deg2rad(2);

frequency = 0.2;

r = reference_path(t, Seed);   % seeded random steps within +-5 deg (reference_path.m); same path for every model and controller


%% Generate noise sequences

noise_enabled = true;

if noise_enabled

    d = sigma_d*randn(1,N);
    v = sqrt(R_sensor)*randn(1,N);

else

    d = zeros(1,N);
    v = zeros(1,N);

end

%% Preallocate arrays

x_true = nan(nx_plant,N);

x_est = nan(nx,N);

y_true = nan(1,N);

y_meas = nan(1,N);

y_est = nan(1,N);

u = nan(1,N);

u_requested = nan(1,N);

uncertainty = nan(1,N);

measurement_available = true(1,N);

solver_failure = false(1,N);

solver_iterations = nan(1,N);


%% Define measurement jamming

measurement_available(~jamming_mask(t, jam_start, Inf)) = false;   % 08_Jamming/jamming_mask.m


%% Closed-loop simulation

y_last = NaN;   % last valid measurement (used by the "hold" baseline)

for k = 1:N


    % Update true plant state

    if k > 1

        x = A_plant*x + B_plant*(u(k-1) + d(k-1));

    end


    % Calculate true angle

    y_true(k) = C_plant*x;


    % Stop if numerical divergence occurs

    if any(~isfinite(x)) || ~isfinite(y_true(k))

        break;

    end


    % Generate sensor measurement

    if measurement_available(k)

        y_meas(k) = y_true(k) + v(k);

    else

        y_meas(k) = NaN;

    end


    % Kalman filter / predictor

    if measurement_available(k)

        y_last = y_meas(k);

    end

    if k > 1 && ~measurement_available(k) && estimator == "hold" && ~isnan(y_last)

        % Baseline: correct towards the frozen last measurement
        [x_hat,P,y_est(k)] = Kalman_Filter_Predictor( ...
            A,B,C,D,Q,R,x_hat,P, ...
            u(k-1),0,y_last, ...
            true);

    elseif k > 1

        [x_hat,P,y_est(k)] = Kalman_Filter_Predictor( ...
            A,B,C,D,Q,R,x_hat,P, ...
            u(k-1),0,y_meas(k), ...
            measurement_available(k));

    else

        y_est(k) = C*x_hat;

    end


    % Stop if estimator diverges numerically

    if any(~isfinite(x_hat))

        break;

    end


    %% Calculate control input

    switch controller_type


        case 'MPC'

            % Supply estimated state to MPC

            xmpc.Plant = x_hat;


            % Calculate optimal control action

            [u_requested(k),info] = ...
                mpcmove(mpcobj,xmpc,[],r(k));


            % Record optimization information

            solver_iterations(k) = info.Iterations;

            solver_failure(k) = info.Iterations <= 0;


        case 'LQG'

            % LQR with estimated state

            u_requested(k) = -K*x_hat + Nbar*r(k);

    end


    % Stop if control calculation diverges

    if ~isfinite(u_requested(k))

        break;

    end


    % Apply physical actuator limits

    u(k) = min(max(u_requested(k),u_min),u_max);


    % Keep MPC informed of the applied input

    if strcmp(controller_type,'MPC')

        xmpc.LastMove = u(k);

    end


    %% Store states and uncertainty

    x_true(:,k) = x;

    x_est(:,k) = x_hat;

    uncertainty(k) = sqrt(max(C*P*C',0));

end


%% Calculate errors

tracking_error = r - y_true;

estimation_error = y_true - y_est;


%% Check constraint violations

angle_violation = abs(y_true) > theta_max;

input_violation = (u > u_max + 1e-8) | ...
                  (u < u_min - 1e-8);

numerical_failure = ~isfinite(y_true) | ~isfinite(u);


%% Store simulation results

sim.model_name = model_name;

sim.controller_type = controller_type;

sim.Seed = Seed;

sim.Ts = Ts;

sim.t = t;

sim.r = r;

sim.jam_start = jam_start;

sim.estimator = estimator;

sim.x_true = x_true;

sim.x_est = x_est;

sim.y_true = y_true;

sim.y_meas = y_meas;

sim.y_est = y_est;

sim.u = u;

sim.u_requested = u_requested;

sim.tracking_error = tracking_error;

sim.estimation_error = estimation_error;

sim.uncertainty = uncertainty;

sim.measurement_available = measurement_available;

sim.solver_failure = solver_failure;

sim.solver_iterations = solver_iterations;

sim.angle_violation = angle_violation;

sim.input_violation = input_violation;

sim.numerical_failure = numerical_failure;

sim.theta_max = theta_max;

sim.u_min = u_min;

sim.u_max = u_max;

end