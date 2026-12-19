%% Step 3: noise levels, Kalman filter Q and R, and model uncertainty
% Everything here is estimated from the open-loop rig runs (step 0) and the
% identified models (step 1), so that steps 4-9 do not rest on hand-picked
% numbers and the paper can discuss how certain the results are.
%
% (1) Noise levels for the simulation. The residual on the validation run
%     is what ARX1 does not explain: v = y - (ARX1 simulation of u).
%       above the excited band (1.67 Hz): measurement noise (accelerometer
%               vibration), white with variance R_v [rad^2]
%       below : real angle motion, modelled as an input-equivalent torque
%               disturbance d, white with std sigma_d [PWM], entering like u:
%               x(k+1) = A x(k) + B (u(k) + d(k))   (the d(t) of the arm equation)
%     Not all of v below 1.67 Hz is disturbance: part of it is driven by u
%     (ARX1's own model error and the arm's nonlinearity), which shows as
%     coherence between u and v. sigma_d is therefore taken from the band
%     f_dist below the input's corner, where u explains almost none of v.
%     sigma_d_upper counts all of v below 1.67 Hz as disturbance: an upper
%     bound for a sensitivity check.
%     Process-noise covariance for a model (A, B): Q = sigma_d^2 * B*B'.
%
% (2) Kalman filter Q and R. The filter with ARX1 runs on the real
%     validation run for Q = cQ*sigma_d^2*B*B' and R = cR*R_v over a grid
%     of scale factors. NIS (mean innovation^2 / predicted innovation
%     variance) near 1 means the filter's Q and R agree with the data. Also
%     reported: the 50-step (0.5 s) open-loop prediction error from the
%     filtered state, which is what a 0.5 s jam leaves you with.
%
% (3) Parameter uncertainty of ARX1, ARX2 and ARX3: n_samp plants drawn
%     from each model's parameter covariance and scored like the ladder
%     (fit vs ARX1 on the fresh input, DC gain ratio). ARX1's covariance is
%     recomputed here by least squares (checked against ARX1); ARX2/ARX3 use
%     the covariance stored with them in step 1 (rsample). Step 9 can use the
%     samples to propagate model uncertainty.
%
% Reads:  1_ARX_identification/ARX1-3.mat, ARX_ladder.mat (optional, for Fig. b)
%         0_Collect_IO_data/openloop_ID_*.mat and openloop_VAL_*.mat (the runs
%         ARX1 was identified and scored on)
% Writes (this folder): noise_parameters.mat, ARX_samples.mat,
%         step3_summary.csv, step3_kalman_check.csv,
%         figures/step3_noise_and_uncertainty.pdf/.png
%
% Written without MATLAB access: untested. Needs the System Identification
% Toolbox (idinput, rsample); no Signal Processing or Statistics Toolbox.

clear; close all; clc;

%% Settings
root = repo_root();                       % any current folder works
here = fullfile(root, '3_Parameter_estimation');
mdir = fullfile(root, '1_ARX_identification');
ddir = fullfile(root, '0_Collect_IO_data');

f_band    = 50/30;    % excited band edge [Hz]: below = angle motion, above = measurement noise
f_dist    = [0.05 0.3];   % band for sigma_d [Hz]: here u explains almost none of v (coherence at the noise floor)
n_samp    = 200;      % plants drawn from each model's parameter covariance
seed_samp = 11;
seed_ref  = 3;  u_band = [0 1/30];  u_amp = 7;   % fresh input of step 1 (fit vs ARX1)
Q_now = 1e-5;  R_now = 1e-4;   % noise in simulate_closed_loop.m today: Q_plant = Q_now*I(16), R_sensor = R_now
save_figs = true;

%% Load ARX1 and the two runs, lined up as in step 1
M1 = load(fullfile(mdir, 'ARX1.mat'));
a = M1.a(:).';  b = M1.b(:).';  Ts = M1.Ts;
na = numel(a) - 1;  nk = find(b ~= 0, 1) - 1;  nb = numel(b) - nk;
[u_id,  y_id]  = load_run(ddir, M1, 'file_id',  'openloop_ID_*.mat');
[u_val, y_val] = load_run(ddir, M1, 'file_val', 'openloop_VAL_*.mat');

%% (1) Noise levels
v = y_val - filter(b, a, u_val);              % residual: what ARX1 does not explain
[v_lf, v_hf] = split_band(v, Ts, f_band);
g   = filter(b, a, [1; zeros(2e4, 1)]);       % impulse response of ARX1
R_v = var(v_hf) / (1 - 2*f_band*Ts);          % white noise with the same power above f_band
to_deg = 180/pi;

% Per band: the input noise d that would explain v's power there, and the
% coherence between u and v (near 0: v is not driven by u, so it is real
% disturbance; with 6 segments, about 0.17 is already "unrelated").
[f, Pv] = psd_welch(v, Ts, 1024);
Cuv = coh_welch(u_val, v, 1024);
G   = freq_arx(a, b, 2*pi*f*Ts);
Pd1 = 2*Ts*abs(G).^2;                         % one-sided PSD of a unit white d through ARX1
edges = [f_dist(1) f_dist(2) 0.7 1.2 f_band 3 6];
fprintf('\nResidual v = y - ARX1 simulation, per band:\n');
fprintf('   band [Hz]     sigma_d seen [PWM]   coherence u-v\n');
for i = 1:numel(edges)-1
    k = f >= edges(i) & f < edges(i+1);
    fprintf('   %4.2f-%4.2f    %6.1f               %4.2f\n', edges(i), edges(i+1), ...
        sqrt(sum(Pv(k))/sum(Pd1(k))), mean(Cuv(k)));
end

% sigma_d from f_dist, where v is disturbance only. Higher up in the band
% the input-driven part (model error, nonlinearity) adds to v; counting it
% as noise gives sigma_d_upper.
k = f >= f_dist(1) & f < f_dist(2);
sigma_d       = sqrt(sum(Pv(k)) / sum(Pd1(k)));   % input-equivalent disturbance [PWM]
sigma_d_upper = std(v_lf) / norm(g);              % all of v below f_band as disturbance
Q_arx1 = sigma_d^2 * (M1.B * M1.B.');             % process-noise covariance for ARX1's states

% Check: simulate the noise model and today's simulation noise, compare with the rig
rng(1);  n = 2e5;
e_d = randn(n, 1);  e_v = randn(n, 1);
y_mod = filter(b, a, sigma_d*e_d) + sqrt(R_v)*e_v;
y_up  = filter(b, a, sigma_d_upper*e_d) + sqrt(R_v)*e_v;
y_now = filter(1, a, sqrt(16*Q_now)*randn(n, 1)) + sqrt(R_now)*randn(n, 1);   % 16 states, each w_i -> y as q^-i/A
[m_lf, m_hf] = split_band(y_mod, Ts, f_band);
[p_lf, p_hf] = split_band(y_up, Ts, f_band);
[c_lf, c_hf] = split_band(y_now, Ts, f_band);
fprintf('\nDisturbance (std, deg)       total   below %.2f Hz   above\n', f_band);
fprintf('  rig, validation run        %5.2f   %5.2f          %5.2f\n', to_deg*[std(v) std(v_lf) std(v_hf)]);
fprintf('  noise model (sigma_d)      %5.2f   %5.2f          %5.2f\n', to_deg*[std(y_mod) std(m_lf) std(m_hf)]);
fprintf('  upper bound (sigma_d_upper)%5.2f   %5.2f          %5.2f\n', to_deg*[std(y_up) std(p_lf) std(p_hf)]);
fprintf('  today''s simulation         %5.2f   %5.2f          %5.2f\n', to_deg*[std(y_now) std(c_lf) std(c_hf)]);
fprintf('sigma_d = %.2f PWM (input-equivalent, %.2f-%.2f Hz), upper bound %.2f PWM\n', ...
    sigma_d, f_dist(1), f_dist(2), sigma_d_upper);
fprintf('R_v = %.2e rad^2 (std %.2f deg)\n', R_v, sqrt(R_v)*to_deg);
fprintf('The rig residual below %.2f Hz that the noise model leaves out is driven by u\n', f_band);
fprintf('(ARX1 model error, nonlinearity). In simulation ARX1 is the plant, so it has no such error.\n\n');

%% (2) Kalman filter Q and R, checked on the real validation run
cQ = [0.1 0.3 1 3 10];   cR = [0.3 1 3];   k_pred = 50;   n_burn = 200;
[QQ, RR] = ndgrid(cQ, cR);
nis = zeros(numel(QQ), 1);  rms_innov = nis;  rms_pred = nis;
for i = 1:numel(QQ)
    [nis(i), rms_innov(i), rms_pred(i)] = kf_check(M1.A, M1.B, M1.C, QQ(i)*Q_arx1, RR(i)*R_v, ...
        u_val, y_val, k_pred, n_burn);
end
kf = table(QQ(:), RR(:), nis, to_deg*rms_innov, to_deg*rms_pred, ...
    'VariableNames', {'Q_scale','R_scale','NIS','innovation_RMS_deg', sprintf('pred_%dstep_RMS_deg', k_pred)});
[nis0, ri0, rp0] = kf_check(M1.A, M1.B, M1.C, 1e-4*eye(size(M1.A,1)), 3e-4, u_val, y_val, k_pred, n_burn);
fprintf('\nKalman filter with ARX1 on the validation run (NIS near 1 = Q and R agree with the data):\n');
disp(kf);
fprintf('Today''s filter (Q = 1e-4*I, R = 3e-4): NIS %.2f, innovation RMS %.2f deg, %d-step RMS %.2f deg\n', ...
    nis0, to_deg*ri0, k_pred, to_deg*rp0);
[~, ib] = min(abs(log(kf.NIS)));
Q_kf_scale = kf.Q_scale(ib);  R_kf_scale = kf.R_scale(ib);
fprintf('NIS closest to 1: Q scale %.1f, R scale %.1f (NIS %.2f)\n', Q_kf_scale, R_kf_scale, kf.NIS(ib));
writetable(kf, fullfile(here, 'step3_kalman_check.csv'));

noise_info = struct('f_band', f_band, 'run_val', string(M1.info.file_val), 'created', string(datetime('now')), ...
    'method', "v = y_val - ARX1 sim; sigma_d from v in f_dist (u-v coherence at the noise floor) as white input disturbance through ARX1; " + ...
              "sigma_d_upper = all of v below f_band; above f_band -> white measurement noise R_v", ...
    'f_dist', f_dist, ...
    'kf_note', "Simulation: plant noise sigma_d, R_v; Kalman filter Q = sigma_d^2*B*B', R = R_v (matched). " + ...
               "Q_kf_scale/R_kf_scale: scales with NIS closest to 1 on the real run, for rig experiments.");
save(fullfile(here, 'noise_parameters.mat'), 'sigma_d', 'sigma_d_upper', 'R_v', 'Q_arx1', 'Q_kf_scale', 'R_kf_scale', 'noise_info');

%% (3) Parameter uncertainty of ARX1, ARX2 and ARX3
% ARX1: the same least-squares problem as arx(z_id, [na nb nk]) in step 1,
% checked against ARX1's own parameters so the order of theta is known.
n0  = max(na, nb + nk - 1);
N   = numel(y_id);
Phi = zeros(N - n0, na + nb);
for k = n0+1 : N
    Phi(k-n0, :) = [-y_id(k-1:-1:k-na).', u_id(k-nk:-1:k-nk-nb+1).'];
end
Y  = y_id(n0+1:N);
th = Phi \ Y;
th_arx1 = [a(2:end), b(nk+1:end)].';
assert(max(abs(th - th_arx1)) < 1e-6 * max(1, max(abs(th_arx1))), ...
    'Least squares here does not reproduce ARX1. Check that the runs are the ones of step 1.');
e   = Y - Phi*th;
lam = (e.'*e) / (numel(Y) - numel(th));
P1  = lam * inv(Phi.'*Phi);                    %#ok<MINV> covariance of theta
P1  = (P1 + P1.') / 2;

% Whiteness of the residuals: the covariance above assumes white residuals
lags = 1:30;
r = arrayfun(@(L) (e(1+L:end).'*e(1:end-L)) / (e.'*e), lags);
n_out = nnz(abs(r) > 1.96/sqrt(numel(e)));
[~, il] = max(abs(r));
fprintf('\nResidual autocorrelation: %d of %d lags outside the 95 %% band (largest %.2f at lag %d).\n', ...
    n_out, numel(lags), r(il), lags(il));
if n_out > 2
    fprintf(['  The residuals are not white (the 10-tap moving average of the angle shows at lags 10, 20).\n' ...
             '  Treat the covariances and the samples as approximate.\n']);
end

rng(seed_ref);   u_ref = idinput(4000, 'rbs', u_band, [-u_amp u_amp]);
y1_ref = filter(b, a, u_ref);
dc1 = sum(b) / sum(a);
names = {'ARX1','ARX2','ARX3'};
Samp = struct();
for m = 1:3
    nm = names{m};
    rng(seed_samp + m);
    S_a = [];  S_b = [];
    if m == 1
        Lc = chol(P1, 'lower');
        for i = 1:n_samp
            ths = th + Lc*randn(numel(th), 1);
            S_a(i,:) = [1, ths(1:na).'];                    %#ok<AGROW>
            S_b(i,:) = [zeros(1, nk), ths(na+1:end).'];     %#ok<AGROW>
        end
    else
        Mm = load(fullfile(mdir, [nm '.mat']));
        if ~isfield(Mm, 'G_idpoly')
            fprintf('%s.mat has no G_idpoly (covariance): skipped.\n', nm);
            continue
        end
        try
            Gs = rsample(Mm.G_idpoly, n_samp);
        catch err
            fprintf('rsample failed for %s (%s): skipped.\n', nm, err.message);
            continue
        end
        for i = 1:n_samp
            Gi = Gs(:,:,i);
            S_a(i,:) = Gi.A;  S_b(i,:) = Gi.B;               %#ok<AGROW>
        end
    end
    max_pole = zeros(n_samp, 1);  dc_ratio = max_pole;  fit_ref_sim = max_pole;
    for i = 1:n_samp
        max_pole(i)    = max(abs(roots(S_a(i,:))));
        dc_ratio(i)    = (sum(S_b(i,:)) / sum(S_a(i,:))) / dc1;
        fit_ref_sim(i) = nrmse_fit(filter(S_b(i,:), S_a(i,:), u_ref), y1_ref);
    end
    stable = max_pole < 1;
    Samp.(nm) = struct('a', S_a, 'b', S_b, 'fit_ref_sim', fit_ref_sim, 'dc_ratio', dc_ratio, ...
        'max_pole', max_pole, 'stable', stable);
    pf = prctile_(fit_ref_sim(stable), [2.5 50 97.5]);  pd = prctile_(dc_ratio(stable), [2.5 50 97.5]);
    fprintf('%s: %d plants from its covariance, %d unstable. Fit vs ARX1 %.1f [%.1f, %.1f] %%, DC ratio %.2f [%.2f, %.2f] (median [95 %% range])\n', ...
        nm, n_samp, nnz(~stable), pf(2), pf(1), pf(3), pd(2), pd(1), pd(3));
end
samp_info = struct('n_samp', n_samp, 'seed', seed_samp, 'lambda_ARX1', lam, 'P_ARX1', P1, 'theta_ARX1', th, ...
    'residual_lags_outside_band', n_out, 'created', string(datetime('now')));
save(fullfile(here, 'ARX_samples.mat'), 'Samp', 'samp_info');

%% Summary table
s1 = Samp.ARX1;  pf = prctile_(s1.fit_ref_sim(s1.stable), [2.5 50 97.5]);  pd = prctile_(s1.dc_ratio(s1.stable), [2.5 50 97.5]);
quantity = ["lambda (ARX1 one-step residual variance)"; "rig disturbance std, total"; ...
    "rig disturbance std, below band edge"; "rig disturbance std, above band edge"; ...
    "sigma_d (input-equivalent disturbance)"; "sigma_d upper bound (all of v below band edge)"; ...
    "R_v (measurement noise variance)"; ...
    "noise model check: simulated std, total"; "today's simulation: std, total"; ...
    "today's simulation: std, below band edge"; "today's simulation: std, above band edge"; ...
    "Kalman filter: Q scale with NIS closest to 1"; "Kalman filter: R scale with NIS closest to 1"; ...
    "Kalman filter, data Q and R: NIS on the real run"; ...
    "ARX1 samples: unstable"; "ARX1 samples: fit vs ARX1, 2.5 %"; "ARX1 samples: fit vs ARX1, median"; ...
    "ARX1 samples: DC ratio, 2.5 %"; "ARX1 samples: DC ratio, 97.5 %"];
value = [lam; to_deg*std(v); to_deg*std(v_lf); to_deg*std(v_hf); sigma_d; sigma_d_upper; R_v; ...
    to_deg*std(y_mod); to_deg*std(y_now); to_deg*std(c_lf); to_deg*std(c_hf); ...
    Q_kf_scale; R_kf_scale; kf.NIS(kf.Q_scale == 1 & kf.R_scale == 1); ...
    nnz(~s1.stable); pf(1); pf(2); pd(1); pd(3)];
unit = ["rad^2"; "deg"; "deg"; "deg"; "PWM"; "PWM"; "rad^2"; "deg"; "deg"; "deg"; "deg"; ...
    "-"; "-"; "-"; "count"; "%"; "%"; "-"; "-"];
T = table(quantity, value, unit);
disp(T);
writetable(T, fullfile(here, 'step3_summary.csv'));

%% Figure: (a) disturbance spectrum, (b) model uncertainty against the ladder
fig_size = [7.16 2.7];   % inches, IEEE two-column width
fig = figure('Name', 'Step 3: noise and uncertainty', 'Color', 'w', 'WindowStyle', 'normal', 'Units', 'inches');
fig.Position(3:4) = fig_size;
light_theme(fig);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ink = [0.15 0.15 0.15];  grey = [0.55 0.55 0.55];
blue = [0.145 0.490 0.878];  orange = [0.957 0.447 0.188];

ax = nexttile(tl);  hold(ax, 'on');  set(ax, 'XScale', 'log', 'YScale', 'log');
w  = 2*pi*f*Ts;
S_mod = 2*Ts*(sigma_d^2*abs(G).^2 + R_v);
S_up  = 2*Ts*(sigma_d_upper^2*abs(G).^2 + R_v);
S_now = 2*Ts*(16*Q_now*abs(freq_arx(a, 1, w)).^2 + R_now);   % 16 states, each w_i -> y as q^-i/A
k = f > 0;
plot(ax, f(k), Pv(k), '-', 'Color', grey, 'LineWidth', 0.8);
plot(ax, f(k), S_mod(k), '-', 'Color', blue, 'LineWidth', 1.1);
plot(ax, f(k), S_up(k), ':', 'Color', blue, 'LineWidth', 1.1);
plot(ax, f(k), S_now(k), '--', 'Color', orange, 'LineWidth', 1.1);
xline(ax, f_band, ':', 'Color', ink);
xlim(ax, [0.05 50]);  ylim(ax, [1e-8 1e-2]);   % the rig's dips at 10, 20, 30, 40 Hz are the zeros of the 10-tap MA filter
xlabel(ax, 'Frequency [Hz]');  ylabel(ax, 'PSD of the disturbance [rad^2/Hz]');
title(ax, '(a) Disturbance on the validation run', 'FontWeight', 'normal');
legend(ax, {'Rig (y - ARX1 simulation)', 'Noise model from data', 'Upper bound (all of v as noise)', 'Today''s simulation'}, ...
    'Location', 'southwest', 'Box', 'off');

ax = nexttile(tl);  hold(ax, 'on');
cloud = struct('ARX1', grey, 'ARX2', blue, 'ARX3', orange);
h = gobjects(0);  lbl = {};
for m = 1:3
    nm = names{m};
    if ~isfield(Samp, nm), continue; end
    sm = Samp.(nm);
    h(end+1) = scatter(ax, sm.fit_ref_sim(sm.stable), sm.dc_ratio(sm.stable), 7, cloud.(nm), ...
        'filled', 'MarkerFaceAlpha', 0.45); %#ok<SAGROW>
    lbl{end+1} = sprintf('%s: plants from its covariance', nm); %#ok<SAGROW>
end
f_lad = fullfile(mdir, 'ARX_ladder.mat');
if isfile(f_lad)
    LD = load(f_lad);  L = LD.ladder(:);
    r = [L.is_rep].';  xr = [L(r).fit_ref_sim];  yr = [L(r).dc_ratio];  nr = [L(r).noise_factor];
    [xr, o] = sort(xr, 'descend');  yr = yr(o);  nr = nr(o);
    h(end+1) = plot(ax, xr, yr, '-o', 'Color', ink, 'MarkerFaceColor', ink, 'MarkerSize', 3, 'LineWidth', 0.9);
    lbl{end+1} = 'Ladder, representative of each level';
    for i = 1:numel(xr)
        if mod(i, 2) == 1, text(ax, xr(i), yr(i), sprintf('  %.2g', nr(i)), 'VerticalAlignment', 'top'); end
    end
end
plot(ax, 100, 1, 'p', 'Color', ink, 'MarkerFaceColor', ink, 'MarkerSize', 7, 'HandleVisibility', 'off');
text(ax, 100, 1, 'ARX1  ', 'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom');
set(ax, 'XDir', 'reverse');
xlabel(ax, 'Fit vs ARX1 [%]');  ylabel(ax, 'DC gain / DC gain of ARX1');
title(ax, '(b) Model uncertainty vs the ladder', 'FontWeight', 'normal');
legend(ax, h, lbl, 'Location', 'northeast', 'Box', 'off');

set(findall(fig, '-property', 'FontName'), 'FontName', 'Times New Roman');
set(findall(fig, '-property', 'FontSize'), 'FontSize', 8);
axs = findall(fig, 'Type', 'axes');
set(axs, 'Box', 'on', 'LineWidth', 0.5, 'XGrid', 'on', 'YGrid', 'on', 'GridAlpha', 0.12, ...
    'Color', 'w', 'XColor', ink, 'YColor', ink, 'GridColor', ink, 'Layer', 'top');
set(findall(fig, 'Type', 'text'), 'Color', ink);
set(findall(fig, 'Type', 'legend'), 'Color', 'w', 'TextColor', ink);
if save_figs
    out = fullfile(here, 'figures');
    if ~isfolder(out), mkdir(out); end
    % exportgraphics saves the on-screen size: undo docking or maximising first
    fig.WindowStyle = 'normal';  fig.Units = 'inches';  fig.Position(3:4) = fig_size;  drawnow;
    exportgraphics(fig, fullfile(out, 'step3_noise_and_uncertainty.pdf'), 'ContentType', 'vector', 'BackgroundColor', 'white');
    exportgraphics(fig, fullfile(out, 'step3_noise_and_uncertainty.png'), 'Resolution', 300, 'BackgroundColor', 'white');
end

%% Local functions
function [u, y] = load_run(ddir, M1, fld, pattern)
    % The run named in ARX1.info (file name only, looked up in ddir), else the
    % newest matching run. Input rebuilt from en and both means removed, as in step 1.
    f = '';
    if isfield(M1, 'info') && isfield(M1.info, fld)
        f = fullfile(ddir, regexprep(char(M1.info.(fld)), '^.*[\\/]', ''));
    end
    if ~isfile(f)
        L = dir(fullfile(ddir, pattern));
        assert(~isempty(L), 'No %s in %s.', pattern, ddir);
        [~, j] = max([L.datenum]);
        f = fullfile(L(j).folder, L(j).name);
        warning('Run named in ARX1.mat not found. Using %s.', L(j).name);
    end
    R = load(f);
    [u_app, last] = applied_input(double(R.u(:)), R.en(:));
    n_skip = 0;
    if isfield(M1, 'info') && isfield(M1.info, 'n_skip'), n_skip = double(M1.info.n_skip); end
    k = (n_skip+1 : last).';
    u = u_app(k) - mean(u_app(k));
    y = double(R.y(k));  y = y(:) - mean(y);
end

function [u_app, last] = applied_input(u, en)
    % As in Run_Bicopter_ARX_Models: input applied at each logged step.
    u = u(:);  en = en(:) ~= 0;  n = numel(u);
    if all(en), en = [true(n-1, 1); false]; end
    if ~en(end), c = n - sum(en); else, c = 1; end
    idx = c + cumsum(en);
    u_app = zeros(n, 1);
    u_app(en) = u(idx(en));
    last = find(en, 1, 'last');
end

function [lo, hi] = split_band(x, Ts, fc)
    % Ideal split at fc by FFT: lo keeps the bins below fc, hi the rest.
    x = x(:);  n = numel(x);
    f = (0:n-1).' / (n*Ts);
    f = min(f, 1/Ts - f);                  % frequency of each two-sided bin
    X = fft(x);
    X(f > fc) = 0;
    lo = real(ifft(X));
    hi = x - lo;
end

function [nis, rms_innov, rms_pred] = kf_check(A, B, C, Q, R, u, y, k_pred, n_burn)
    % Kalman filter (same equations as Kalman_Filter_Predictor) on a measured
    % run. nis: mean innovation^2 / predicted innovation variance after n_burn
    % samples. rms_pred: error of k_pred-step open-loop predictions from the
    % filtered state (every 25 samples), i.e. what a k_pred-sample jam leaves.
    n = size(A, 1);  x = zeros(n, 1);  P = 1e-2 * eye(n);
    N = numel(y);  X = zeros(n, N);  z = nan(N, 1);  nu = nan(N, 1);
    for k = 2:N
        xp = A*x + B*u(k-1);
        Pp = A*P*A.' + Q;
        S  = C*Pp*C.' + R;
        K  = Pp*C.' / S;
        nu(k) = y(k) - C*xp;
        z(k)  = nu(k)^2 / S;
        x = xp + K*nu(k);
        IKC = eye(n) - K*C;
        P = IKC*Pp*IKC.' + K*R*K.';
        P = (P + P.') / 2;
        X(:, k) = x;
    end
    nis = mean(z(n_burn+1:end));
    rms_innov = sqrt(mean(nu(n_burn+1:end).^2));
    starts = n_burn+1 : 25 : N - k_pred;
    err = zeros(numel(starts), 1);
    for i = 1:numel(starts)
        k0 = starts(i);  x = X(:, k0);
        for j = 0:k_pred-1
            x = A*x + B*u(k0+j);
        end
        err(i) = y(k0+k_pred) - C*x;
    end
    rms_pred = sqrt(mean(err.^2));
end

function C = coh_welch(x, y, nseg)
    % Magnitude-squared coherence of x and y, same segments as psd_welch.
    % With few segments it is biased up (about 1/segments for unrelated x, y).
    x = x(:) - mean(x);  y = y(:) - mean(y);
    w = 0.5 - 0.5*cos(2*pi*(0:nseg-1).'/(nseg-1));
    starts = 1 : nseg/2 : numel(x) - nseg + 1;
    Sxx = zeros(nseg, 1);  Syy = Sxx;  Sxy = Sxx;
    for s = starts
        X = fft(w .* x(s:s+nseg-1));  Y = fft(w .* y(s:s+nseg-1));
        Sxx = Sxx + abs(X).^2;  Syy = Syy + abs(Y).^2;  Sxy = Sxy + conj(X) .* Y;
    end
    C = abs(Sxy).^2 ./ (Sxx .* Syy);
    C = C(1:nseg/2+1);
end

function [f, P] = psd_welch(x, Ts, nseg)
    % One-sided PSD, Hann window, 50 % overlap (no Signal Processing Toolbox).
    x = x(:) - mean(x);
    w = 0.5 - 0.5*cos(2*pi*(0:nseg-1).'/(nseg-1));
    starts = 1 : nseg/2 : numel(x) - nseg + 1;
    P = zeros(nseg, 1);
    for s = starts
        X = fft(w .* x(s:s+nseg-1));
        P = P + abs(X).^2;
    end
    P = P / (numel(starts) * sum(w.^2)) * Ts;   % two-sided density
    P = 2 * P(1:nseg/2+1);  P([1 end]) = P([1 end]) / 2;
    f = (0:nseg/2).' / (nseg*Ts);
end

function H = freq_arx(a, b, w)
    % B(e^jw) / A(e^jw), coefficients in powers of q^-1
    zi = exp(-1i * w(:));
    H = polyval(fliplr(b(:).'), zi) ./ polyval(fliplr(a(:).'), zi);
end

function p = prctile_(x, pct)
    % Percentiles by linear interpolation (no Statistics Toolbox).
    x = sort(x(:));  n = numel(x);
    p = interp1((1:n).' - 0.5, x, n * pct(:).' / 100, 'linear', 'extrap');
    p = min(max(p, x(1)), x(end));
end

function f = nrmse_fit(y_hat, y_ref)
    f = 100 * (1 - norm(y_ref - y_hat) / norm(y_ref - mean(y_ref)));
end

function light_theme(fig)
    % Paper figures stay light also with MATLAB's dark theme (R2025a+).
    try
        theme(fig, 'light');
    catch
    end
end

function root = repo_root()
% Repo root: the folder that holds setup_paths.m and 1_ARX_identification/.
% Looked for from this file's folder, then the file open in the editor,
% then the current folder, so the script runs with any current folder.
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
