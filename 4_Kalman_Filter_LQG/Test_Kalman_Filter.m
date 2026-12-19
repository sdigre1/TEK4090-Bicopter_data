clear;
clc;
close all;

rng(1);

%% Paths: works with any current folder (the repo is found from this file)
root = repo_root();
addpath(root); setup_paths();

%% Load identified model
model = load(fullfile(root,'1_ARX_identification','ARX3.mat')); % Change this to which model you want to test (ARX1 or ARX2 or ARX3)

A = model.A;
B = model.B;
C = model.C;
D = model.D;
Ts = model.Ts;

%% Simulation parameters
t = 0:Ts:15;
N = length(t);

%% State initialization
nx = size(A,1);

x = zeros(nx,1);
x_hat = zeros(nx,1);

P = eye(nx);

%% Noise covariance matrices
Q = 1e-4 * eye(nx);
R = 3e-4;

%% Initialization
x_true = zeros(nx,N);
x_est = zeros(nx,N);

y_true = zeros(1,N);
y_meas = zeros(1,N);
y_est = zeros(1,N);

uncertainty = zeros(1,N);
uncertainty(1) = sqrt(C*P*C');

%% Input signal
u = 0.2*sin(2*pi*0.5*t);

%% Jamming interval
jam_start = 5;
jam_end = 9;

%% Simulation
for k = 2:N

    % Simulated physical system
    w = chol(Q,'lower')*randn(nx,1);

    x_true(:,k) = A*x_true(:,k-1) + B*u(k-1) + w;

    y_true(k) = C*x_true(:,k) + D*u(k);

    y_meas(k) = y_true(k) + sqrt(R)*randn;

    % Measurement availability
    measurement_available = ...
        ~(t(k) >= jam_start && t(k) < jam_end);

    y_filter = y_meas(k);

    if ~measurement_available
        y_filter = NaN;
    end

    % Kalman filter/predictor
    [x_est(:,k), P, y_est(k)] = ...
        Kalman_Filter_Predictor( ...
        A,B,C,D,Q,R,x_est(:,k-1),P, ...
        u(k-1),u(k),y_filter,measurement_available);

    uncertainty(k) = sqrt(max(C*P*C',0));

end

%% Plot 1: Angle estimation
figure;
plot(t,y_true,'k','LineWidth',1.5);
hold on;
plot(t,y_meas,'.','Color',[0.7 0.7 0.7]);
plot(t,y_est,'b--','LineWidth',1.5);
xline(jam_start,'r--','Jamming starts');
xline(jam_end,'r--','Jamming ends');
grid on;
xlabel('Time [s]');
ylabel('Angle [rad]');
title('Kalman filter/predictor');
legend('True angle','Measured angle','Estimated angle');

%% Plot 2: Estimation error
figure;
plot(t,y_true-y_est,'LineWidth',1.5);
xline(jam_start,'r--');
xline(jam_end,'r--');
grid on;
xlabel('Time [s]');
ylabel('Estimation error [rad]');
title('Estimation error');

%% Plot 3: Estimation uncertainty
figure;
plot(t,uncertainty,'LineWidth',1.5);
xline(jam_start,'r--');
xline(jam_end,'r--');
grid on;
xlabel('Time [s]');
ylabel('Standard deviation [rad]');
title('Estimation uncertainty');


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
