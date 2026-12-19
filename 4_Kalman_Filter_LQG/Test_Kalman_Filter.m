clear;
clc;
close all;

rng(1);

%% Load identified model
model = load('../Identified_Models/ARX3.mat'); % Change this to which model you want to test (ARX1 or ARX2 or ARX3)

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