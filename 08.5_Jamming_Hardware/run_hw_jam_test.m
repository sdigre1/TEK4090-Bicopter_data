%% Step 8 on the rig: LQG with the angle measurement jammed
% One rig run per press of Run. Before the first run:
%   1. make_hw_lqg.m with the same model_name (puts HW in the workspace)
%   2. Build, Deploy & Start Bicopter_LQG_jam.slx (USB), then unplug USB,
%      power switch to battery, read the IP in the Diagnostic Viewer.
% The reference is sent to the board as one array (same TCP protocol as
% Task 9 of Run_Bicopter_Experiments.mlx). The jam is coded into it: while
% jammed the value sent is r + 10, and the model takes jam = (value > 5),
% r = value - 10*jam. During the jam the angle is still measured and logged
% (it is the truth), only the controller does not see it.
% Saves runs/<model>_<jam|nojam>_s<seed>_<stamp>.mat/.csv and a figure.
% The raw log is saved first (_raw.mat). To analyse a run again without the
% rig, set reanalyse = true (uses D in the workspace, or raw_file).
% Untested on the rig (20 Dec).

clc;

%% Settings

IPADRR     = '172.20.10.2';   % Arduino IP, read it in the Diagnostic Viewer
model_name = "ARX1";          % must be the model the board was built with
seed       = 301;             % reference path (reference_path.m)
run_jam    = true;            % false: same reference without jamming
jam_start  = 10;              % [s] (simulation: 5 s; here 10 s to let the motors settle)
dur        = 2500;            % samples (25 s: 15 s jammed, as in the simulation)
theta_max  = 0.3;             % [rad] angle limit around y0, as in the simulation
reanalyse  = false;           % true: no rig run, analyse the last run again
                              % (D still in the workspace, or raw_file below)
raw_file   = "";              % e.g. "runs/ARX1_nojam_s301_261220_123456_raw.mat"


%% Paths and controller

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);              % repo root (this folder is 08.5_Jamming_Hardware)
addpath(root);
setup_paths();
S  = load(fullfile(here, "hw_lqg_" + model_name + ".mat"));
HW = S.HW;
Ts = HW.Ts;


%% Reference and jam flag

t   = (0:dur-1).' * Ts;
r   = reference_path(t, seed, struct('t_jam', jam_start));   % deviation from y0 [rad]
jam = run_jam & (t >= jam_start);
r_sent = r + 10*jam;


%% Run on the rig (keep clear of the propellers)

out_dir = fullfile(here, 'runs');
if ~isfolder(out_dir), mkdir(out_dir); end
tags = ["nojam" "jam"];
meta = struct('model_name',model_name, 'seed',seed, 'run_jam',run_jam, 'jam_start',jam_start, ...
    'dur',dur, 'theta_max',theta_max, 'IP',IPADRR);

if reanalyse
    if strlength(raw_file) > 0
        L = load(fullfile(here, raw_file));  D = L.D;  meta = L.meta;  base = L.base;
        if meta.model_name ~= model_name || meta.run_jam ~= run_jam || meta.seed ~= seed
            error('Set model_name, seed and run_jam as in %s.', raw_file);
        end
    elseif exist('D', 'var') && exist('base', 'var') && numel(D) == 4*dur
        fprintf('Analysing the last run again (D in the workspace).\n');
    elseif exist('D', 'var') && numel(D) == 4*dur
        base = fullfile(out_dir, sprintf('%s_%s_s%d_%s', model_name, tags(run_jam+1), seed, ...
            char(datetime('now','Format','yyMMdd_HHmmss'))));
        save(base + "_raw.mat", 'D', 'meta', 'base');
        fprintf('Analysing the last run again (D in the workspace), raw log saved.\n');
    else
        error('No run to analyse: D is not in the workspace and raw_file is empty.');
    end
else
    base = fullfile(out_dir, sprintf('%s_%s_s%d_%s', model_name, tags(run_jam+1), seed, ...
        char(datetime('now','Format','yyMMdd_HHmmss'))));
    fprintf('%s, seed %d, jam %s: %d s run starts now.\n', model_name, seed, ...
        string(run_jam), round(dur*Ts));
    tcp = tcpclient(IPADRR, 25000, 'Timeout', 60);
    flush(tcp);
    write(tcp, r_sent, 'single');
    en = 0;
    while en == 0                       % wait until the board starts streaming
        dat = read(tcp, 4, 'double');
        en  = dat(4);
    end
    D = read(tcp, 4*dur, 'double');
    clear tcp
    save(base + "_raw.mat", 'D', 'meta', 'base');    % raw log first, so a later error loses nothing
end

D = D(:);                           % column vectors from here on
y_abs = D(1:4:end);  u = D(2:4:end);  r_log = D(3:4:end);  en = D(4:4:end);


%% Decode and reconstruct the controller offline

jam_log = r_log > 5;
y = y_abs - HW.y0;                  % deviation [rad]
n = numel(y);
% The board does not log y_hat; rerun the same controller on the logged angle
z = zeros(size(HW.A,1),1);  y_hat = nan(n,1);  u_check = nan(n,1);
for k = 1:n
    y_hat(k) = HW.C(2,:)*z;
    yu = y(k);  if jam_log(k), yu = y_hat(k); end
    in = [r_log(k) - 10*jam_log(k); yu];
    u_check(k) = HW.C(1,:)*z + HW.D(1,:)*in;
    z = HW.A*z + HW.B*in;
end
r_dec = r_log - 10*jam_log;


%% Results

ok   = en(:) == 1;
k0   = find(jam_log, 1, 'first');
viol = abs(y) > theta_max & ok;
t_settle = 2;                       % [s] the arm starts on its rest, ~10 deg below y0
pre  = ok & ~jam_log & t >= t_settle;  dur_j = ok & jam_log;
rmse = @(e) rad2deg(sqrt(mean(e.^2)));
fprintf('\nTracking RMSE (from %g s): before jam %.2f deg, during jam %.2f deg\n', ...
    t_settle, rmse(r_dec(pre) - y(pre)), rmse(r_dec(dur_j) - y(dur_j)));
fprintf('Mean tracking error (r - angle): before jam %.2f deg, during jam %.2f deg\n', ...
    rad2deg(mean(r_dec(pre) - y(pre))), rad2deg(mean(r_dec(dur_j) - y(dur_j))));
fprintf('One-step prediction error before the jam (filter sees the angle): RMS %.2f deg\n', ...
    rmse(y(pre) - y_hat(pre)));
fprintf('Prediction error of the filter during jam: RMS %.2f deg, max %.2f deg\n', ...
    rmse(y(dur_j) - y_hat(dur_j)), rad2deg(max(abs(y(dur_j) - y_hat(dur_j)))));
fprintf('Max |angle - y0| %.1f deg, max |u| %.1f PWM, en = 0 samples %d\n', ...
    rad2deg(max(abs(y(ok)))), max(abs(u(ok))), nnz(~ok));
% The board's controller runs before the log starts, so its state is not zero
% at k = 1 while the offline copy starts from zero; the difference dies out
% in ~0.2 s. After that the two must agree.
chk = ok & t >= 0.5;
fprintf('u logged vs reconstructed (after 0.5 s): max diff %.2g PWM (should be ~0.1 or less)\n', ...
    max(abs(u(chk) - min(max(u_check(chk), -HW.u_max), HW.u_max))));
if isempty(k0)
    fprintf('No jam in this run.\n');
elseif any(viol(1:k0-1))
    fprintf('Angle limit broken before the jam.\n');
else
    kv = find(viol & jam_log, 1, 'first');
    if isempty(kv)
        fprintf('Constraint holdover >= %.1f s (censored: no violation during the jam).\n', t(n) - t(k0));
    else
        fprintf('Constraint holdover %.2f s (|angle - y0| > %.2f rad).\n', t(kv) - t(k0), theta_max);
    end
end


%% Save and plot

T = table(t, r_dec, y_abs, y, y_hat, u, u_check, double(jam_log), en, ...
    'VariableNames', {'t_s','r_rad','y_abs_rad','y_rad','y_hat_rad','u','u_check','jam','en'});
writetable(T, base + ".csv");
save(base + ".mat", 'T', 'HW', 'meta');

fig = figure('Color','w','Name',char(model_name + " rig jam test"));
try, theme(fig,'light'); catch, end
tl = tiledlayout(fig, 2, 1, 'TileSpacing','compact');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax, t, rad2deg(r_dec), 'k--', 'DisplayName','Reference');
plot(ax, t, rad2deg(y), 'Color',[0 0.447 0.741], 'DisplayName','Angle (measured, logged)');
plot(ax, t, rad2deg(y_hat), 'Color',[0.85 0.325 0.098], 'DisplayName','Filter prediction');
if ~isempty(k0), xline(ax, t(k0), ':k', 'Jam', 'HandleVisibility','off'); end
yline(ax, rad2deg(theta_max)*[-1 1], ':r', 'HandleVisibility','off');
ylabel(ax, 'Angle - y_0 [deg]'); legend(ax, 'Location','best');
title(ax, sprintf('%s, seed %d, %s', model_name, seed, tags(run_jam+1)));
ax2 = nexttile(tl); grid(ax2,'on'); hold(ax2,'on');
plot(ax2, t, u, 'Color',[0 0.447 0.741]);
ylabel(ax2, 'u [PWM]'); xlabel(tl, 'Time [s]');
try, exportgraphics(fig, base + ".png", 'Resolution', 150); catch, end
fprintf('\nSaved %s.*\n', base);
