function [K, Nbar] = create_lqg(A,B,C,D)

%% Number of states

nx = size(A,1);


%% LQR weighting matrices

Q_lqr = (C'*C);

R_lqr = 3e-4;   % from tune_lqr.m (20 Dec, rig noise, +-5 deg step reference, run_261220_004707; same as at +-6): smallest R with no saturation at |u| <= 15


%% Calculate optimal LQR gain

[K,~,poles] = dlqr(A,B,Q_lqr,R_lqr);


%% Verify nominal closed-loop stability

assert(all(abs(poles) < 1), ...
    'The nominal LQR closed-loop system is unstable.');


%% Calculate reference tracking gain

assert(all(D(:) == 0), ...
    'This implementation assumes D = 0.');

Gdc = C*((eye(nx) - A + B*K)\B);

assert(abs(Gdc) > 1e-10, ...
    'Cannot calculate the reference tracking gain.');

Nbar = 1/Gdc;

end