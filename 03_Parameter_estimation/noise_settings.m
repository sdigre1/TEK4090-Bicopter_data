function NS = noise_settings(kf_mode)
%NOISE_SETTINGS Noise levels measured on the rig in step 3.
%   NS = NOISE_SETTINGS() or NOISE_SETTINGS("sim") reads noise_parameters.mat, written by
%   Estimate_noise_and_uncertainty.m in this folder. Every simulation and
%   Kalman filter from step 4 on takes its noise from here, so they all
%   use the same numbers instead of their own guesses.
%
%   Noise model (ARX1 is the simulated plant, states x, input u in PWM):
%       x(k+1) = A x(k) + B (u(k) + d(k)),   d ~ N(0, sigma_d^2)   [PWM]
%       y_m(k) = C x(k) + v(k),               v ~ N(0, R_v)         [rad]
%   d stands for everything that moves the arm that u does not explain
%   (air, motors, cable), v for the accelerometer noise. sigma_d is taken
%   where the rig residual is not driven by u (step 3); sigma_d_upper also
%   counts ARX1's model error and the arm's nonlinearity as noise. Use it
%   only as a pessimistic sensitivity check.
%
%   Use:
%       NS = noise_settings();
%       d  = NS.sigma_d * randn(1, N);       % plant: x = A*x + B*(u + d)
%       v  = sqrt(NS.R_v) * randn(1, N);     % sensor: y_m = y + v
%       Q  = NS.Q_kf(model.B);               % Kalman filter for that model
%       R  = NS.R_kf;
%
%   Kalman filter mode (one setting, the same for every model):
%       NS = noise_settings("sim");   % default: Q_kf, R_kf = the measured
%                                     % noise (q = 1, R = 1). Use in all
%                                     % simulations (decided 19 Dec).
%       NS = noise_settings("rig");   % hardware tests: Q_kf x Q_rig_scale,
%                                     % R_kf x R_rig_scale (step 3: NIS
%                                     % closest to 1 on the real VAL run).
%   Only Q_kf and R_kf change. sigma_d and R_v (the simulated plant noise)
%   are the same in both modes.
%
%   Fields
%       sigma_d      input-equivalent disturbance std [PWM]
%       sigma_d_upper  upper bound on sigma_d [PWM] (all of the residual as noise)
%       R_v          measurement-noise variance [rad^2]
%       Q_kf         @(B) sigma_d^2*(B*B'): the same disturbance in the
%                    states of the model the filter uses (its own B)
%       R_kf         R_v ("sim") or R_rig_scale*R_v ("rig").
%       Q_rig_scale, R_rig_scale
%                    scales on Q_kf and R_kf that gave NIS closest to 1 on
%                    the real validation run (step 3). Applied by "rig".
%       kf_mode      "sim" or "rig", the mode these Q_kf/R_kf belong to
%       info         where the numbers come from

if nargin < 1 || isempty(kf_mode), kf_mode = "sim"; end
kf_mode = lower(string(kf_mode));
assert(any(kf_mode == ["sim" "rig"]), 'noise_settings: kf_mode must be "sim" or "rig".');

here = fileparts(mfilename('fullpath'));
file = fullfile(here, 'noise_parameters.mat');
if ~isfile(file)
    error(['%s is missing. Run 03_Parameter_estimation/' ...
        'Estimate_noise_and_uncertainty.m first.'], file);
end
S = load(file);
if ~isfield(S, 'sigma_d_upper'), S.sigma_d_upper = S.sigma_d; end   % older step 3 output

NS.sigma_d     = S.sigma_d;
NS.sigma_d_upper = S.sigma_d_upper;
NS.R_v         = S.R_v;
NS.Q_kf        = @(B) S.sigma_d^2 * (B(:) * B(:).');
NS.R_kf        = S.R_v;
NS.Q_rig_scale = S.Q_kf_scale;
NS.R_rig_scale = S.R_kf_scale;
if kf_mode == "rig"
    qs = S.Q_kf_scale;  rs = S.R_kf_scale;
    NS.Q_kf = @(B) qs * S.sigma_d^2 * (B(:) * B(:).');
    NS.R_kf = rs * S.R_v;
end
NS.kf_mode     = kf_mode;
NS.info        = S.noise_info;
end
