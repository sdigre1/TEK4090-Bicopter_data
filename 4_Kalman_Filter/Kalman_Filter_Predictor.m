%THIS IS THE KALMAN FILTER/PREDICTOR. REUSE THIS FUNCTION ONCE HAMSE HAS
%FINISHED THE THREE STATE SPACE MODELS

function [x_hat, P, y_hat] = Kalman_Filter_Predictor( ...
    A, B, C, D, Q, R, x_hat, P, ...
    u_previous, u_current, y_measured, measurement_available)

I = eye(size(A,1));

%% Prediction
x_pred = A*x_hat + B*u_previous;
P_pred = A*P*A' + Q;

%% Measurement correction
if measurement_available

    K = (P_pred*C') / (C*P_pred*C' + R);

    innovation = y_measured - (C*x_pred + D*u_current);

    x_hat = x_pred + K*innovation;

    P = (I-K*C)*P_pred*(I-K*C)' + K*R*K';

else

    % Prediction only during jamming
    x_hat = x_pred;
    P = P_pred;

end

%% Maintain covariance symmetry
P = (P + P')/2;

%% Estimated output
y_hat = C*x_hat + D*u_current;

end