%% Step 8 on the rig: LQG controller matrices for Bicopter_LQG_jam.slx
% Run this BEFORE Build, Deploy & Start of 08.5_Jamming_Hardware/Bicopter_LQG_jam.slx:
% the model reads HW.A, HW.B, HW.C, HW.D and HW.y0 from the base workspace
% when it is built, so the board carries one model's controller at a time.
% Change model_name, run this, rebuild and redeploy to test another model.
%
% Controller = the LQG of the simulation (create_lqg.m: same K and Nbar) with
% the steady-state Kalman gain for noise_settings("rig") (Q x 3, R x 0.3,
% decided 19 Dec), written as one discrete state-space block
%   inputs  [r; y_used]   reference and angle, both deviations from y0 [rad]
%   outputs [u; y_hat]    input [PWM] and the filter's predicted angle [rad]
% State z(k) = x_hat(k|k-1). While jammed the model feeds y_hat back as
% y_used, so the innovation is zero and the filter only predicts with the
% model: the same holdover as Kalman_Filter_Predictor.m in the simulation.
%
% Untested on the rig (20 Dec). Python check of the same equations: see the
% printout below (closed-loop poles with the true plant ARX1).

clear HW;
clc;

%% Settings

model_name = "ARX3";        % "ARX1", "ARX2" or "ARX3"
kf_mode    = "rig";         % noise_settings mode for the Kalman filter


%% Paths

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);              % repo root (this folder is 08.5_Jamming_Hardware)
addpath(root);
setup_paths();


%% Model and noise

M  = load(fullfile(root,'01_ARX_identification',model_name + ".mat"));
A = M.A;  B = M.B(:);  C = M.C(:).';  nx = size(A,1);
NS = noise_settings(kf_mode);
Q  = NS.Q_kf(B);
R  = NS.R_kf;


%% LQR (same as the simulation) and steady-state Kalman gain

[K, Nbar] = create_lqg(A, B, C, 0);

P = Q;                                   % predicted covariance, Riccati iteration
for it = 1:50000
    Pn = A*P*A' + Q - (A*P*C')*((C*P*C' + R)\(C*P*A'));
    Pn = (Pn + Pn')/2;
    if max(abs(Pn(:) - P(:))) < 1e-12*max(1, max(abs(P(:)))), P = Pn; break; end
    P = Pn;
end
assert(it < 50000, 'Kalman Riccati iteration did not converge.');
Lf = (P*C') / (C*P*C' + R);              % update gain: x(k|k) = z + Lf*(y - C*z)


%% Controller in state-space form, inputs [r; y_used], outputs [u; y_hat]

I  = eye(nx);
Ac = (A - B*K) * (I - Lf*C);
Bc = [B*Nbar, (A - B*K)*Lf];
Cc = [-K*(I - Lf*C); C];
Dc = [Nbar, -K*Lf; 0, 0];

assert(all(abs(eig(Ac)) < 1), 'Controller matrix Ac is unstable.');


%% Operating point: the identified models are deviations from the ID run mean

[~, id_run] = fileparts(string(M.info.file_id));   % run name without extension
D_id = load(fullfile(root,'00_Collect_IO_data', id_run + ".mat"));
y0 = mean(D_id.y);                       % [rad], about 14 deg for the +-15 runs
% Only a fallback: since 20 Dec the board measures y0 itself at the start of
% every run (u = 0, see run_hw_lqg_test.m), because the battery moves it.
u0 = mean(D_id.u);                       % [PWM], about 0.6: neglected


%% Check: closed loop with the true plant ARX1 (as in the simulation)

P1 = load(fullfile(root,'01_ARX_identification','ARX1.mat'));
Ap = P1.A; Bp = P1.B(:); Cp = P1.C(:).';
% plant x(k+1) = Ap x + Bp u, y = Cp x; controller with y_used = y
Acl = [Ap + Bp*Dc(1,2)*Cp, Bp*Cc(1,:); Bc(:,2)*Cp, Ac];
rho = max(abs(eig(Acl)));
Bcl = [Bp*Dc(1,1); Bc(:,1)];
dc_r_to_y = [Cp, zeros(1,nx)] * ((eye(2*nx) - Acl) \ Bcl);


%% Store for the Simulink model

HW = struct('A',Ac, 'B',Bc, 'C',Cc, 'D',Dc, 'y0',y0, 'u0',u0, ...
    'model_name',model_name, 'kf_mode',kf_mode, 'K',K, 'Nbar',Nbar, 'Lf',Lf, ...
    'Ts',M.Ts, 'u_max',15, 'theta_max',0.3, 'created',string(datetime('now')));
save(fullfile(here, "hw_lqg_" + model_name + ".mat"), 'HW');


%% Short build folder
% The repo path is ~175 characters, so Simulink's build files under
% slprj/ pass the Windows 260-character limit. Build in C:\sl_build instead
% (only for this MATLAB session; run this script again after a restart).
if ispc
    build_dir = 'C:\sl_build';
    Simulink.fileGenControl('set', 'CacheFolder', build_dir, ...
        'CodeGenFolder', build_dir, 'createDir', true);
    fprintf('Simulink build folder set to %s\n', build_dir);
end


fprintf('HW controller for %s (Kalman filter "%s"), %d states.\n', model_name, kf_mode, nx);
fprintf('  Nbar = %.4g, |K| = %.4g, |Lf| = %.4g\n', Nbar, norm(K), norm(Lf));
fprintf('  Fallback y0 = %.2f deg (mean of %s); the board measures y0 at the start of each run\n', rad2deg(y0), id_run);
fprintf('  Closed loop with ARX1 as plant: largest pole %.4f, DC gain r -> y %.3f\n', rho, dc_r_to_y);
fprintf('Now Build, Deploy & Start Bicopter_LQG_jam.slx (it reads HW from the workspace),\n');
fprintf('then run run_hw_lqg_test.m with model_name = "%s".\n', model_name);
