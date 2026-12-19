%% Initialization

clear;
clc;
close all;


%% Paths: step folders (Kalman filter, MPC)

addpath(repo_root());   % any current folder works (see repo_root at the end)

root = setup_paths();

results_dir = fullfile(root,'07_CL_validation_no_jamming','results');

Seed = 1;
rng(Seed);


%% Load identified model (MPC and Kalman filter)

model_name = 'ARX1'; % Change to ARX2 or ARX3 for each experiment

model = load(fullfile(root,'01_ARX_identification',[model_name '.mat']));

A = model.A;
B = model.B;
C = model.C;
D = model.D;
Ts = model.Ts;

nx = size(A,1);


%% Establish common reference plant

% Keep ARX1 as the reference plant for all experiments

plant = load(fullfile(root,'01_ARX_identification','ARX1.mat'));

A_plant = plant.A;
B_plant = plant.B;
C_plant = plant.C;
D_plant = plant.D;

nx_plant = size(A_plant,1);

% Verify compatibility
assert(abs(Ts - plant.Ts) < 1e-9, ...
    'Plant and identified model must have the same sample time.');

assert(all(D(:) == 0) && all(D_plant(:) == 0), ...
    'This simulation assumes no direct feedthrough.');


%% State initialization

x = zeros(nx_plant,1);
x_hat = zeros(nx,1);

P = eye(nx);


%% Kalman filter covariance matrices

% Measured rig noise (step 3, noise_settings.m): Q = sigma_d^2*B*B' (own B), R = R_v
NS = noise_settings();
Q = NS.Q_kf(B);
R = NS.R_kf;


%% Reference plant and sensor noise

% Input disturbance d ~ N(0,sigma_d^2), x(k+1) = A x + B (u + d); sensor noise R_v
sigma_d = NS.sigma_d;
R_sensor = NS.R_v;


%% Create MPC controller

mpcobj = create_mpc(A,B,C,D,Ts);

% Initialize MPC state
xmpc = mpcstate(mpcobj);


%% Simulation settings

Tsim = 20;
t = 0:Ts:Tsim;
N = length(t);

theta_max = 0.3; % Angular limit [rad]


%% Reference signal

amplitude = deg2rad(2);
frequency = 0.2;

r = reference_path(t, Seed);   % seeded random steps within +-5 deg (reference_path.m); same path for every model and controller


%% Preallocate arrays

x_true = zeros(nx_plant,N);
x_est = zeros(nx,N);

y_true = zeros(1,N);
y_meas = zeros(1,N);
y_est = zeros(1,N);

u = zeros(1,N);

uncertainty = zeros(1,N);

solver_failure = false(1,N);
solver_iterations = zeros(1,N);


%% Closed-loop simulation

for k = 1:N

    % Update true plant state with previous control input
    if k > 1

        d = sigma_d*randn;

        x = A_plant*x + B_plant*(u(k-1) + d);

    end

    % Calculate true angle
    y_true(k) = C_plant*x;

    % Generate noisy sensor measurement
    y_meas(k) = y_true(k) + sqrt(R_sensor)*randn;

    % No jamming during nominal validation
    measurement_available = true;

    % Kalman filter
    if k > 1

        [x_hat,P,y_est(k)] = Kalman_Filter_Predictor( ...
            A,B,C,D,Q,R,x_hat,P, ...
            u(k-1),0,y_meas(k),measurement_available);

    else

        % Known initial state
        y_est(k) = C*x_hat;

    end

    % Provide estimated state to MPC
    xmpc.Plant = x_hat;

    % Calculate optimal control input
    [u(k),info] = mpcmove(mpcobj,xmpc,[],r(k));
    solver_iterations(k) = info.Iterations;

    % Record MPC solver failures
    solver_failure(k) = info.Iterations <= 0;

    % Store states
    x_true(:,k) = x;
    x_est(:,k) = x_hat;

    % Store angle estimation uncertainty
    uncertainty(k) = sqrt(max(C*P*C',0));

end


%% Calculate tracking and estimation errors

tracking_error = r - y_true;

estimation_error = y_true - y_est;


%% Calculate performance metrics

% Reference tracking
RMSE_tracking = rad2deg(sqrt(mean(tracking_error.^2)));

Max_tracking_error = rad2deg(max(abs(tracking_error)));

% State estimation
RMSE_estimation = rad2deg(sqrt(mean(estimation_error.^2)));

Max_estimation_error = rad2deg(max(abs(estimation_error)));

% Control effort
RMS_control = sqrt(mean(u.^2));

Max_control = max(abs(u));

% Control input variation
delta_u = diff(u);

RMS_delta_u = sqrt(mean(delta_u.^2));

% Constraint violations (number of samples)
Angle_violations = sum(abs(y_true) > theta_max);

Input_violations = sum(u > mpcobj.MV.Max + 1e-8 | ...
                       u < mpcobj.MV.Min - 1e-8);

% Number of MPC solver failures
Solver_failures = sum(solver_failure);


%% Display results

results = table( ...
    string(model_name), ...
    Seed, ...
    RMSE_tracking, ...
    Max_tracking_error, ...
    RMSE_estimation, ...
    Max_estimation_error, ...
    RMS_control, ...
    Max_control, ...
    RMS_delta_u, ...
    Angle_violations, ...
    Input_violations, ...
    Solver_failures);

disp(results);


%% Plot 1: Reference tracking

figure;

plot(t,rad2deg(r),'k--','LineWidth',1.5);
hold on;

plot(t,rad2deg(y_true),'b','LineWidth',1.5);

xlabel('Time [s]');
ylabel('Angle [deg]');
title(['Reference tracking - ' model_name]);
legend('Reference','True angle');
grid on;


%% Plot 2: Kalman filter estimation

figure;

plot(t,rad2deg(y_true),'k','LineWidth',1.5);
hold on;

plot(t,rad2deg(y_meas),'.','Color',[0.7 0.7 0.7]);

plot(t,rad2deg(y_est),'b--','LineWidth',1.5);

xlabel('Time [s]');
ylabel('Angle [deg]');
title(['Kalman filter estimation - ' model_name]);
legend('True angle','Measured angle','Estimated angle');
grid on;


%% Plot 3: Tracking and estimation errors

figure;

subplot(2,1,1);

plot(t,rad2deg(tracking_error),'LineWidth',1.5);
xlabel('Time [s]');
ylabel('Error [deg]');
title('Tracking error');
grid on;

subplot(2,1,2);

plot(t,rad2deg(estimation_error),'LineWidth',1.5);
xlabel('Time [s]');
ylabel('Error [deg]');
title('Estimation error');
grid on;


%% Plot 4: MPC control input

figure;

plot(t,u,'LineWidth',1.5);
hold on;

yline(mpcobj.MV.Max,'r--');
yline(mpcobj.MV.Min,'r--');

xlabel('Time [s]');
ylabel('Control input');
title(['Control effort - ' model_name]);
grid on;


%% Plot 5: Estimation uncertainty

figure;

plot(t,rad2deg(uncertainty),'LineWidth',1.5);

xlabel('Time [s]');
ylabel('Standard deviation [deg]');
title(['Estimation uncertainty - ' model_name]);
grid on;


%% Save simulation data

save(fullfile(results_dir,['Nominal_' model_name '.mat']), ...
    'model_name','Ts','t','r', ...
    'x_true','x_est','y_true','y_meas','y_est','u', ...
    'tracking_error','estimation_error', ...
    'uncertainty','solver_failure','results');


%% Save results to CSV file

filename = fullfile(results_dir,'nominal_validation_results.csv');

if isfile(filename)

    writetable(results,filename, ...
        'WriteMode','append', ...
        'WriteVariableNames',false);

else

    writetable(results,filename);

end


%% Local functions
function root = repo_root()
% Repo root: the folder that holds setup_paths.m.
% Looked for from this file's folder, then the file open in the editor,
% then the current folder, so the script runs with any current folder
% (Run button, Run Section or typed in the Command Window).
    starts = {fileparts(mfilename('fullpath'))};
    try
        starts{end+1} = fileparts(matlab.desktop.editor.getActiveFilename);
    catch
    end
    starts{end+1} = pwd;
    for i = 1:numel(starts)
        d = starts{i};
        for up = 0:2
            if ~isempty(d) && isfile(fullfile(d, 'setup_paths.m'))
                root = d;
                return
            end
            d = fileparts(d);
        end
    end
    error(['Cannot find the repo (the folder with setup_paths.m). Open the ' ...
        'script from the repo, or make the repo root the current folder.']);
end
