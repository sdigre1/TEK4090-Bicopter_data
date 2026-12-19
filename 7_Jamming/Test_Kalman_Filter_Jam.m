%% Step 7: Kalman filter / predictor in a jam (open loop)
% Same plant, noise and filters as step 4 (4_Kalman_Filter_LQG/
% Test_Kalman_Filter.m), but from jam_start to jam_end the angle
% measurement is jammed (jamming_mask.m in this folder) and each filter
% only predicts: this is the model-based holdover of step 8. The script
% shows how far each model's estimate drifts during the jam, whether the
% filter's own sigma follows the real error, and how fast the filter
% recovers once the measurement is back.
%
% The simulated plant is ARX1 with the noise measured on the rig in step 3
% (noise_settings.m). Each model (ARX1, ARX2, ARX3) runs its own Kalman
% filter (Kalman_Filter_Predictor.m) on the same measurements.
% Open loop: the input is known and the same for every model, a 0.2 Hz
% sine that moves ARX1 about +-2 deg, like the closed-loop reference.
% The filter for each model uses Q = sigma_d^2*B*B' with the model's own
% B and R = R_v, so only the model differs between the three filters.
% Step 8 adds a baseline estimator (e.g. hold the last measurement) to
% this comparison; the closed loop in a jam is run with
% 6_CL_validation_no_jamming/simulate_closed_loop.m.
%
% Results: printed table, kalman_jam_summary.csv and
% figures/kalman_jam.pdf/png in this folder.

clear; clc; close all;

%% Paths: works with any current folder (the repo is found from this file)
root = repo_root();
addpath(root); setup_paths();
here = fullfile(root, '7_Jamming');
mdir = fullfile(root, '1_ARX_identification');

%% Settings
names     = {'ARX1', 'ARX2', 'ARX3'};
Tsim      = 15;            % [s]
jam_start = 5;             % [s] measurements lost from here ...
jam_end   = 9;             % [s] ... until here
seeds     = 1:50;          % noise realisations, the same for every model
show_seed = 1;             % run shown in panel (a)
t_check   = [0.5 1 2 4];   % [s] after jam start: prediction error reported
t_settle  = 2;             % [s] filter start-up left out of the pre-jam RMSE
save_figs = true;

NS = noise_settings();
P1 = load(fullfile(mdir, 'ARX1.mat'));          % simulated plant ("truth")
Ts = P1.Ts;
t  = (0:round(Tsim/Ts)).' * Ts;   N = numel(t);
dc1 = P1.C * ((eye(size(P1.A, 1)) - P1.A) \ P1.B);   % ARX1 DC gain [rad/PWM]
u  = deg2rad(2) / abs(dc1) * sin(2*pi*0.2*t);        % about 2.4 PWM amplitude
avail = jamming_mask(t, jam_start, jam_end);          % measurement available

%% Same plant runs for every model
Y = zeros(N, numel(seeds));  YM = Y;
for s = 1:numel(seeds)
    [Y(:, s), YM(:, s)] = simulate_plant(P1, u, NS, seeds(s));
end

%% Kalman filter of each model on those runs
M   = numel(names);
err = zeros(N, numel(seeds), M);   % true angle - estimated angle [rad]
sig = zeros(N, M);                 % the filter's own 1-sigma of the angle [rad]
yh_show = zeros(N, M);
for m = 1:M
    G = load(fullfile(mdir, [names{m} '.mat']));
    assert(abs(G.Ts - Ts) < 1e-12 && all(G.D(:) == 0), '%s: different Ts or D ~= 0', names{m});
    Q = NS.Q_kf(G.B);  R = NS.R_kf;
    for s = 1:numel(seeds)
        [yh, sd] = run_filter(G, Q, R, u, YM(:, s), avail);
        err(:, s, m) = Y(:, s) - yh;
        if s == 1, sig(:, m) = sd; end      % P does not depend on the data
        if seeds(s) == show_seed, yh_show(:, m) = yh; end
    end
end

%% Numbers
to_deg = 180/pi;
rms_t  = squeeze(sqrt(mean(err.^2, 2))) * to_deg;    % N x M, RMS over runs
pre    = t >= t_settle & t < jam_start;
post   = t >= jam_end + 1;
k_chk  = arrayfun(@(dt) find(t >= jam_start + dt - 1e-9, 1), t_check);
k_chk  = min(k_chk, find(~avail, 1, 'last'));        % stay inside the jam
T = table(string(names(:)), 'VariableNames', {'Model'});
T.RMSE_before_jam_deg = sqrt(mean(rms_t(pre, :).^2, 1)).';
for i = 1:numel(t_check)
    T.(['err_jam_' strrep(sprintf('%g', t_check(i)), '.', 'p') 's_deg']) = rms_t(k_chk(i), :).';
end
T.filter_sigma_end_of_jam_deg = sig(k_chk(end), :).' * to_deg;
T.RMSE_after_jam_deg  = sqrt(mean(rms_t(post, :).^2, 1)).';
fprintf('\nKalman filter with the rig noise: sigma_d = %.1f PWM, R_v = %.2e rad^2 (%.2f deg)\n', ...
    NS.sigma_d, NS.R_v, sqrt(NS.R_v)*to_deg);
fprintf('Plant ARX1, %d runs, jam %.0f-%.0f s. Errors are RMS over the runs [deg].\n\n', ...
    numel(seeds), jam_start, jam_end);
disp(T);
fprintf(['Before the jam the filter error is below the sensor noise (%.2f deg).\n' ...
    'In the jam the error grows towards the arm''s own wander, the same for every model.\n'], ...
    sqrt(NS.R_v)*to_deg);
writetable(T, fullfile(here, 'kalman_jam_summary.csv'));

%% Figure: (a) one run, (b) error over time, RMS over the runs
col = {[0.098 0.098 0.098], [0.145 0.490 0.878], [0.957 0.447 0.188]};   % ARX1-3 as in step 2
ink = [0.15 0.15 0.15];  grey = [0.62 0.62 0.62];  jam_col = [0.93 0.93 0.93];
fig_size = [7.16 2.6];   % inches, IEEE two-column width
fig = figure('Name', 'Step 7: Kalman filter in a jam', 'Color', 'w', ...
    'WindowStyle', 'normal', 'Units', 'inches');
fig.Position(3:4) = fig_size;
light_theme(fig);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax = nexttile(tl);  hold(ax, 'on');
k1 = find(seeds == show_seed, 1);
yl = to_deg * [min(YM(:, k1)) max(YM(:, k1))] + [-1 1];
patch(ax, [jam_start jam_end jam_end jam_start], yl([1 1 2 2]), jam_col, ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax, t(avail), to_deg*YM(avail, k1), '.', 'Color', grey, 'MarkerSize', 3);
plot(ax, t, to_deg*Y(:, k1), '-', 'Color', ink, 'LineWidth', 1.0);
for m = 1:M
    plot(ax, t, to_deg*yh_show(:, m), '--', 'Color', col{m}, 'LineWidth', 0.9);
end
ylim(ax, yl);  xlim(ax, t([1 end]));
xlabel(ax, 'Time [s]');  ylabel(ax, 'Angle [deg]');
title(ax, '(a) One run: plant ARX1, filters ARX1-3', 'FontWeight', 'normal');
legend(ax, [{'Measured', 'True (ARX1 plant)'}, strcat(names, ' estimate')], ...
    'Location', 'southwest', 'Box', 'off', 'NumColumns', 2);
text(ax, (jam_start + jam_end)/2, yl(2), 'jammed', 'HorizontalAlignment', 'center', ...
    'VerticalAlignment', 'top');

ax = nexttile(tl);  hold(ax, 'on');
ymax = 1.3 * max([rms_t(t >= 1, :), to_deg*sig(t >= 1, :)], [], 'all');
patch(ax, [jam_start jam_end jam_end jam_start], [0 0 ymax ymax], jam_col, ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');
for m = 1:M
    plot(ax, t, rms_t(:, m), '-', 'Color', col{m}, 'LineWidth', 1.0);
end
for m = 1:M
    plot(ax, t, to_deg*sig(:, m), ':', 'Color', col{m}, 'LineWidth', 1.0);
end
yline(ax, sqrt(NS.R_v)*to_deg, '-', 'Color', grey, 'LineWidth', 0.6);
ylim(ax, [0 ymax]);  xlim(ax, [1 t(end)]);
xlabel(ax, 'Time [s]');  ylabel(ax, 'Angle estimation error, RMS [deg]');
title(ax, sprintf('(b) Error over %d runs (solid) and filter \\sigma (dotted)', numel(seeds)), ...
    'FontWeight', 'normal');
legend(ax, [strcat(names, ' error'), strcat(names, ' \sigma'), {'Sensor noise'}], ...
    'Location', 'northwest', 'Box', 'off', 'NumColumns', 2);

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
    exportgraphics(fig, fullfile(out, 'kalman_jam.pdf'), 'ContentType', 'vector', 'BackgroundColor', 'white');
    exportgraphics(fig, fullfile(out, 'kalman_jam.png'), 'Resolution', 300, 'BackgroundColor', 'white');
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
