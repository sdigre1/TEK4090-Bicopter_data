clear;
clc;
close all;

rng(1);

%% Add the step folders (Kalman filter is in 4_Kalman_Filter_LQG)
root = repo_root(); addpath(root); setup_paths();   % any current folder works

%% Load identified model
model = load(fullfile(root,'1_ARX_identification','ARX1.mat'));

A = model.A;
B = model.B;
C = model.C;
D = model.D;
Ts = model.Ts;

nx = size(A,1);

%% Create MPC controller
mpcobj = create_mpc(A, B, C, D, Ts);

xmpc = mpcstate(mpcobj);

%% Simulation parameters
Tsim = 20;
t = 0:Ts:Tsim;
N = length(t);

%% Sinusoidal reference angle
amplitude = deg2rad(2);
frequency = 0.2;

r = amplitude*sin(2*pi*frequency*t);

%% State initialization
x = zeros(nx,1);
x_hat = zeros(nx,1);

P = eye(nx);

%% Kalman filter noise covariance matrices
Q = 1e-4 * eye(nx);
R = 3e-4;

%% Process noise generation
LQ = chol(Q,'lower');

%% Store simulation results
x_true = zeros(nx,N);
x_est = zeros(nx,N);

y_true = zeros(1,N);
y_meas = zeros(1,N);
y_est = zeros(1,N);

u = zeros(1,N);

uncertainty = zeros(1,N);

%% Closed-loop simulation
for k = 1:N

    % 1. Calculate true angle
    y_true(k) = C*x;

    % 2. Generate noisy angle measurement
    y_meas(k) = y_true(k) + sqrt(R)*randn;

    % 3. Measurement availability (no jamming)
    measurement_available = true;

    % 4. Kalman filter/predictor
    if k > 1

        [x_hat, P, y_est(k)] = ...
            Kalman_Filter_Predictor( ...
            A, B, C, D, Q, R, x_hat, P, ...
            u(k-1), 0, y_meas(k), ...
            measurement_available);

    else

        y_est(k) = C*x_hat;

    end

    % 5. Provide estimated states to MPC
    xmpc.Plant = x_hat;

    % 6. Calculate optimal control input
    u(k) = mpcmove(mpcobj, xmpc, [], r(k));

    % 7. Store states and estimation uncertainty
    x_true(:,k) = x;
    x_est(:,k) = x_hat;

    uncertainty(k) = sqrt(max(C*P*C',0));

    % 8. Update simulated physical system
    if k < N

        w = LQ*randn(nx,1);

        x = A*x + B*u(k) + w;

    end

end

%% Plot 1: Reference tracking
figure;

plot(t, rad2deg(r), 'k--', 'LineWidth', 1.5);
hold on;

plot(t, rad2deg(y_true), 'b', 'LineWidth', 1.5);
plot(t, rad2deg(y_est), 'r--', 'LineWidth', 1.5);

grid on;
xlabel('Time [s]');
ylabel('Angle [deg]');
title('MPC with Kalman filter: Reference tracking');

legend('Reference angle', ...
    'True angle', ...
    'Estimated angle');

%% Plot 2: Tracking and estimation errors
figure;

subplot(2,1,1);

plot(t, rad2deg(r-y_true), 'LineWidth', 1.5);

grid on;
xlabel('Time [s]');
ylabel('Tracking error [deg]');
title('Reference tracking error');

subplot(2,1,2);

plot(t, rad2deg(y_true-y_est), 'LineWidth', 1.5);

grid on;
xlabel('Time [s]');
ylabel('Estimation error [deg]');
title('Kalman filter estimation error');

%% Plot 3: Control effort
figure;

plot(t, u, 'b', 'LineWidth', 1.5);
hold on;

yline(7, 'r--');
yline(-7, 'r--');

grid on;
xlabel('Time [s]');
ylabel('Control input');
title('MPC control effort');

legend('Control input', ...
    'Upper constraint', ...
    'Lower constraint');

%% Plot 4: Estimation uncertainty
figure;

plot(t, rad2deg(uncertainty), 'LineWidth', 1.5);

grid on;
xlabel('Time [s]');
ylabel('Standard deviation [deg]');
title('Kalman filter estimation uncertainty');



%% Performance evaluation
% Tracking error
tracking_error = r - y_true;

% Estimation error
estimation_error = y_true - y_est;

% Reference tracking performance
RMSE_tracking = rad2deg(sqrt(mean(tracking_error.^2)));
Max_tracking_error = rad2deg(max(abs(tracking_error)));

% Estimation performance
RMSE_estimation = rad2deg(sqrt(mean(estimation_error.^2)));
Max_estimation_error = rad2deg(max(abs(estimation_error)));

% Control effort
RMS_control = sqrt(mean(u.^2));
Max_control = max(abs(u));

% Control input variation
delta_u = diff(u);
RMS_delta_u = sqrt(mean(delta_u.^2));

%% Display results
fprintf('\n--- Performance evaluation ---\n');

fprintf('Tracking RMSE:          %.4f deg\n', RMSE_tracking);
fprintf('Maximum tracking error: %.4f deg\n', Max_tracking_error);

fprintf('Estimation RMSE:        %.4f deg\n', RMSE_estimation);
fprintf('Maximum estimation error: %.4f deg\n', Max_estimation_error);

fprintf('RMS control input:      %.4f\n', RMS_control);
fprintf('Maximum control input:  %.4f\n', Max_control);
fprintf('RMS input variation:    %.4f\n', RMS_delta_u);


%% Local functions
function root = repo_root()
% Repo root: the folder that holds setup_paths.m and 1_ARX_identification/.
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
            if ~isempty(d) && isfile(fullfile(d, 'setup_paths.m')) ...
                    && isfolder(fullfile(d, '1_ARX_identification'))
                root = d;
                return
            end
            d = fileparts(d);
        end
    end
    error(['Cannot find the repo (the folder with setup_paths.m). Open the ' ...
        'script from the repo, or make the repo root the current folder.']);
end
