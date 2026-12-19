%% Step 4: Kalman filter with the rig's noise, no jamming
% The simulated plant is ARX1 with the noise measured on the rig in step 3
% (noise_settings.m). Each model (ARX1, ARX2, ARX3) runs its own Kalman
% filter (Kalman_Filter_Predictor.m) on the same measurements, which are
% always available here. The script checks how well each filter tracks
% the true angle and whether it is honest about its own error:
%   est_RMSE_deg       RMS of (true angle - estimate) after start-up
%   filter_sigma_deg   the filter's own 1-sigma of the angle
%   within_2sigma_pct  share of samples with |error| <= 2 sigma (95 if honest)
%   mean_NIS           innovation^2 / its predicted variance (1 if honest)
% ARX1 is also the plant, so its filter is the matched one: it should give
% about 95 % and NIS 1. ARX2 and ARX3 show what the model error does.
%
% The same filters with the measurement jammed are tested in step 7:
% 7_Jamming/Test_Kalman_Filter_Jam.m.
%
% Open loop: the input is known and the same for every model, a 0.2 Hz
% sine that moves ARX1 about +-2 deg, like the closed-loop reference.
% The filter for each model uses Q = sigma_d^2*B*B' with the model's own
% B and R = R_v, so only the model differs between the three filters.
%
% Results: printed table, kalman_test_summary.csv and
% figures/kalman_test.pdf/png in this folder.

clear; clc; close all;

%% Paths: works with any current folder (the repo is found from this file)
root = repo_root();
addpath(root); setup_paths();
here = fullfile(root, '4_Kalman_Filter_LQG');
mdir = fullfile(root, '1_ARX_identification');

%% Settings
names     = {'ARX1', 'ARX2', 'ARX3'};
Tsim      = 15;            % [s]
seeds     = 1:50;          % noise realisations, the same for every model
show_seed = 1;             % run shown in panel (a)
t_settle  = 2;             % [s] filter start-up left out of the numbers
save_figs = true;

NS = noise_settings();
P1 = load(fullfile(mdir, 'ARX1.mat'));          % simulated plant ("truth")
Ts = P1.Ts;
t  = (0:round(Tsim/Ts)).' * Ts;   N = numel(t);
dc1 = P1.C * ((eye(size(P1.A, 1)) - P1.A) \ P1.B);   % ARX1 DC gain [rad/PWM]
u  = deg2rad(2) / abs(dc1) * sin(2*pi*0.2*t);        % about 2.4 PWM amplitude
avail = true(N, 1);                                   % no jamming in step 4

%% Same plant runs for every model
Y = zeros(N, numel(seeds));  YM = Y;
for s = 1:numel(seeds)
    [Y(:, s), YM(:, s)] = simulate_plant(P1, u, NS, seeds(s));
end

%% Kalman filter of each model on those runs
M   = numel(names);
err = zeros(N, numel(seeds), M);   % true angle - estimated angle [rad]
NIS = nan(N, numel(seeds), M);     % normalised innovation squared [-]
sig = zeros(N, M);                 % the filter's own 1-sigma of the angle [rad]
yh_show = zeros(N, M);
for m = 1:M
    G = load(fullfile(mdir, [names{m} '.mat']));
    assert(abs(G.Ts - Ts) < 1e-12 && all(G.D(:) == 0), '%s: different Ts or D ~= 0', names{m});
    Q = NS.Q_kf(G.B);  R = NS.R_kf;
    for s = 1:numel(seeds)
        [yh, sd, nis] = run_filter(G, Q, R, u, YM(:, s), avail);
        err(:, s, m) = Y(:, s) - yh;
        NIS(:, s, m) = nis;
        if s == 1, sig(:, m) = sd; end      % P does not depend on the data
        if seeds(s) == show_seed, yh_show(:, m) = yh; end
    end
end

%% Numbers (after start-up, over all runs)
to_deg = 180/pi;
ss     = t >= t_settle;
rms_t  = squeeze(sqrt(mean(err.^2, 2))) * to_deg;    % N x M, RMS over runs
e_ss   = err(ss, :, :);
s_ss   = permute(sig(ss, :), [1 3 2]);               % Nss x 1 x M
sens   = sqrt(NS.R_v) * to_deg;                      % raw sensor error [deg]
T = table(string(names(:)), 'VariableNames', {'Model'});
T.est_RMSE_deg      = squeeze(sqrt(mean(e_ss.^2, [1 2]))) * to_deg;
T.filter_sigma_deg  = mean(sig(ss, :), 1).' * to_deg;
T.within_2sigma_pct = squeeze(mean(abs(e_ss) <= 2*s_ss, [1 2])) * 100;
T.mean_NIS          = squeeze(mean(NIS(ss, :, :), [1 2], 'omitnan'));
T.sensor_noise_deg  = repmat(sens, M, 1);
fprintf('\nKalman filter with the rig noise, no jamming: sigma_d = %.1f PWM, R_v = %.2e rad^2 (%.2f deg)\n', ...
    NS.sigma_d, NS.R_v, sens);
fprintf(['Plant ARX1, %d runs of %g s, first %g s left out. An honest filter has\n' ...
    'about 95 %% of its errors within 2 sigma and mean NIS 1.\n\n'], numel(seeds), Tsim, t_settle);
disp(T);
for m = 1:M
    if T.mean_NIS(m) < 0.8 || T.within_2sigma_pct(m) > 99
        verdict = 'too pessimistic (sigma larger than the real error)';
    elseif T.mean_NIS(m) > 1.25 || T.within_2sigma_pct(m) < 90
        verdict = 'overconfident (sigma smaller than the real error)';
    else
        verdict = 'honest';
    end
    fprintf('%s: error %.2f deg (%.0f %% of the sensor noise), sigma %.2f deg, %.0f %% within 2 sigma, NIS %.2f: %s.\n', ...
        names{m}, T.est_RMSE_deg(m), 100*T.est_RMSE_deg(m)/sens, T.filter_sigma_deg(m), ...
        T.within_2sigma_pct(m), T.mean_NIS(m), verdict);
end
writetable(T, fullfile(here, 'kalman_test_summary.csv'));

%% Figure: (a) one run, (b) error over time, RMS over the runs
col = {[0.098 0.098 0.098], [0.145 0.490 0.878], [0.957 0.447 0.188]};   % ARX1-3 as in step 2
ink = [0.15 0.15 0.15];  grey = [0.62 0.62 0.62];
fig_size = [7.16 2.6];   % inches, IEEE two-column width
fig = figure('Name', 'Step 4: Kalman filter, no jamming', 'Color', 'w', ...
    'WindowStyle', 'normal', 'Units', 'inches');
fig.Position(3:4) = fig_size;
light_theme(fig);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile(tl);  hold(ax, 'on');
k1 = find(seeds == show_seed, 1);
yl = to_deg * [min(YM(:, k1)) max(YM(:, k1))] + [-1 1];
plot(ax, t, to_deg*YM(:, k1), '.', 'Color', grey, 'MarkerSize', 3);
plot(ax, t, to_deg*Y(:, k1), '-', 'Color', ink, 'LineWidth', 1.0);
for m = 1:M
    plot(ax, t, to_deg*yh_show(:, m), '--', 'Color', col{m}, 'LineWidth', 0.9);
end
ylim(ax, yl);  xlim(ax, t([1 end]));
xlabel(ax, 'Time [s]');  ylabel(ax, 'Angle [deg]');
title(ax, '(a) One run: plant ARX1, filters ARX1-3', 'FontWeight', 'normal');
legend(ax, [{'Measured', 'True (ARX1 plant)'}, strcat(names, ' estimate')], ...
    'Location', 'southwest', 'Box', 'off', 'NumColumns', 2);

ax = nexttile(tl);  hold(ax, 'on');
ymax = 1.6 * max([max(rms_t(ss, :), [], 'all'), max(to_deg*sig(ss, :), [], 'all'), sens]);
for m = 1:M
    plot(ax, t, rms_t(:, m), '-', 'Color', col{m}, 'LineWidth', 1.0);
end
for m = 1:M
    plot(ax, t, to_deg*sig(:, m), ':', 'Color', col{m}, 'LineWidth', 1.0);
end
yline(ax, sens, '-', 'Color', grey, 'LineWidth', 0.6);
ylim(ax, [0 ymax]);  xlim(ax, t([1 end]));
xlabel(ax, 'Time [s]');  ylabel(ax, 'Angle estimation error, RMS [deg]');
title(ax, sprintf('(b) Error over %d runs (solid) and filter \\sigma (dotted)', numel(seeds)), ...
    'FontWeight', 'normal');
legend(ax, [strcat(names, ' error'), strcat(names, ' \sigma'), {'Sensor noise'}], ...
    'Location', 'north', 'Box', 'off', 'NumColumns', 4);

set(findall(fig, '-property', 'FontName'), 'FontName', 'Times New Roman');
set(findall(fig, '-property', 'FontSize'), 'FontSize', 8);
set(findall(fig, 'Type', 'axes'), 'Box', 'on', 'LineWidth', 0.5, 'XGrid', 'on', 'YGrid', 'on', ...
    'GridAlpha', 0.12, 'Color', 'w', 'XColor', ink, 'YColor', ink, 'GridColor', ink, 'Layer', 'top');
set(findall(fig, 'Type', 'text'), 'Color', ink);
set(findall(fig, 'Type', 'legend'), 'Color', 'w', 'TextColor', ink);
if save_figs
    out = fullfile(here, 'figures');
    if ~isfolder(out), mkdir(out); end
    % exportgraphics saves the on-screen size: undo docking or maximising first
    fig.WindowStyle = 'normal';  fig.Units = 'inches';  fig.Position(3:4) = fig_size;  drawnow;
    exportgraphics(fig, fullfile(out, 'kalman_test.pdf'), 'ContentType', 'vector', 'BackgroundColor', 'white');
    exportgraphics(fig, fullfile(out, 'kalman_test.png'), 'Resolution', 300, 'BackgroundColor', 'white');
end


%% Local functions
function [y, ym] = simulate_plant(P1, u, NS, seed)
% ARX1 driven by u plus the input disturbance d, measured with noise v.
    rng(seed, 'twister');
    N = numel(u);
    d = NS.sigma_d * randn(N, 1);
    v = sqrt(NS.R_v) * randn(N, 1);
    x = zeros(size(P1.A, 1), 1);
    y = zeros(N, 1);
    for k = 2:N
        x = P1.A*x + P1.B*(u(k-1) + d(k-1));
        y(k) = P1.C*x;
    end
    ym = y + v;
end

function [yh, sd, nis] = run_filter(G, Q, R, u, ym, avail)
% The team's Kalman_Filter_Predictor on one run; prediction only when ~avail.
% nis(k) is the normalised innovation squared of update k, computed from the
% same prediction step as in Kalman_Filter_Predictor (NaN when jammed).
    n = size(G.A, 1);  N = numel(u);
    x = zeros(n, 1);  P = eye(n);
    yh = zeros(N, 1);  sd = zeros(N, 1);  nis = nan(N, 1);
    yh(1) = G.C*x;  sd(1) = sqrt(G.C*P*G.C');
    for k = 2:N
        if avail(k)
            x_pred = G.A*x + G.B*u(k-1);
            P_pred = G.A*P*G.A' + Q;
            nis(k) = (ym(k) - G.C*x_pred - G.D*u(k))^2 / (G.C*P_pred*G.C' + R);
        end
        [x, P, yh(k)] = Kalman_Filter_Predictor(G.A, G.B, G.C, G.D, Q, R, x, P, ...
            u(k-1), u(k), ym(k), avail(k));
        sd(k) = sqrt(max(G.C*P*G.C', 0));
    end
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
