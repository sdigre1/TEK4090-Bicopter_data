%% Bonus: MPC with the angle jammed on the rig, MPC solved on the PC
% The board (Bicopter_MPC_pc.slx) sends [angle, u applied, missed-packet
% count, packet status] every 10 ms. This script runs the Kalman filter and
% the MPC of the simulation on the PC and sends u back as one single per
% decision. The board holds the last u it got, so a late packet means the
% old u stays on for another sample; the board tells which u it applied, so
% the filter always uses the true input. Motors stop after 0.2 s without a
% packet (end of run, crash, lost WiFi).
%
% Timing: u for sample k+1 is computed from the angle at k and the filter's
% one-step prediction, so a reply within 10 ms is on time. If many replies are
% late (see the printout), set N_hold = 2 or 5: the MPC then decides every
% N_hold samples with the model lifted to that period (A^N, sum A^i B), and
% the board holds each u for N_hold samples.
%
% Jam: after jam_start the filter stops using the angle (predicts only), the
% angle is still logged as the truth. Untested on the rig (20 Dec).

clc;

%% Settings

IPADRR     = '172.20.10.12';   % Arduino IP, read it in the Diagnostic Viewer
model_name = "ARX1";          % model used by the PC's filter and MPC

seed       = 301;             % reference path (reference_path.m)
run_jam    = true;            % false: same reference without jamming
jam_start  = 10;              % [s] from the start of the reference
T_run      = 25;              % [s] reference phase (15 s jammed)
T_init     = 3;               % [s] before the reference: u = 0 (calibration, filter settles)
calibrate_y0 = true;          % true: operating point y0 = mean angle at u = 0 from
                              % 1 to 2 s of this run (the battery moves it by
                              % several deg); false: mean of the ID run (19 Dec)
N_hold     = 1;               % MPC period in samples (1 = 10 ms)
theta_max  = 0.3;             % [rad] angle limit around y0


%% Paths, model, filter and MPC

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fileparts(here);
addpath(root);
setup_paths();

M  = load(fullfile(root,'01_ARX_identification',model_name + ".mat"));
A = M.A;  B = M.B(:);  C = M.C(:).';  Ts = M.Ts;  nx = size(A,1);
NS = noise_settings("rig");
Q  = NS.Q_kf(B);  R = NS.R_kf;

[~, id_run] = fileparts(string(M.info.file_id));
D_id = load(fullfile(root,'00_Collect_IO_data', id_run + ".mat"));
y0 = mean(D_id.y);
y0_id = y0;

Al = A^N_hold;  Bl = zeros(nx,1);
for i = 0:N_hold-1, Bl = Bl + A^i*B; end
oldV = mpcverbosity('off');
mpcobj = create_mpc(Al, Bl, C, 0, Ts*N_hold);
mpcverbosity(oldV);
if N_hold > 1
    mpcobj.PredictionHorizon = max(5, round(50/N_hold));
    mpcobj.ControlHorizon    = max(2, round(10/N_hold));
end
mpcobj.OV.Min = -theta_max;  mpcobj.OV.Max = theta_max;
xmpc = mpcstate(mpcobj);


%% Reference (deviation from y0) and jam, on the 10 ms grid

n_init = round(T_init/Ts);
n_run  = round(T_run/Ts);
n      = n_init + n_run;
t      = ((0:n-1).' - n_init) * Ts;          % 0 at the start of the reference
r      = zeros(n,1);
r(n_init+1:end) = reference_path(t(n_init+1:end), seed, struct('t_jam', jam_start));
jam    = run_jam & (t >= jam_start);


%% Logs

y_abs = nan(n,1); u_app = nan(n,1); miss = nan(n,1); en = nan(n,1);
y_hat = nan(n,1); u_sent = nan(n,1); t_pc = nan(n,1); solve_ms = nan(n,1);
qp_fail = false(n,1);


%% Run on the rig (keep clear of the propellers)

% Warm-up: the first mpcmove call is much slower than the rest, do it now
xw = mpcstate(mpcobj);
for i = 1:3, mpcmove(mpcobj, xw, [], 0); end
tw = tic;  mpcmove(mpcobj, xw, [], 0);
fprintf('MPC warm-up done, one solve takes %.1f ms.\n', 1000*toc(tw));

out_dir = fullfile(here, 'runs');
if ~isfolder(out_dir), mkdir(out_dir); end
tags = ["nojam" "jam"];
base = fullfile(out_dir, sprintf('%s_%s_s%d_N%d_%s', model_name, tags(run_jam+1), seed, N_hold, ...
    char(datetime('now','Format','yyMMdd_HHmmss'))));
meta = struct('model_name',model_name, 'seed',seed, 'run_jam',run_jam, 'jam_start',jam_start, ...
    'T_run',T_run, 'T_init',T_init, 'N_hold',N_hold, 'theta_max',theta_max, 'y0',y0, 'IP',IPADRR);

fprintf('%s MPC on the PC, seed %d, jam %s, N_hold %d: %.0f s run starts now.\n', ...
    model_name, seed, string(run_jam), N_hold, (n)*Ts);
% EnableTransferDelay false switches off Nagle's algorithm: without it the PC
% holds back each 4-byte packet until the last one is acknowledged, which
% (with the board's delayed ACKs) gave bursts and gaps of up to 1.4 s.
tcp = tcpclient(IPADRR, 25000, 'Timeout', 2, 'EnableTransferDelay', false);
pause(0.5); flush(tcp);
write(tcp, single(0), 'single');             % first packet: motors on at u = 0

x_hat = zeros(nx,1);  P = eye(nx);  j = 0;  j_sent = 0;  t0 = tic;
n_cal = round([1 2]/Ts);                     % calibration window [samples]
try
while j < n
    % read one sample (blocking), then any others already waiting
    got = 0;
    while got == 0 || tcp.NumBytesAvailable >= 32
        Dk = read(tcp, 4, 'double');
        if numel(Dk) < 4, error('No data from the board (timeout).'); end
        j = j + 1;  got = got + 1;
        if j > n, break; end
        y_abs(j) = Dk(1); u_app(j) = Dk(2); miss(j) = Dk(3); en(j) = Dk(4);
        t_pc(j) = toc(t0);
        % Operating point from this run: mean angle at u = 0, 1 to 2 s
        if calibrate_y0 && j == n_cal(2)
            y0 = mean(y_abs(n_cal(1):n_cal(2)));
            x_hat = zeros(nx,1);  P = eye(nx);       % filter starts here
        end
        % Kalman filter on the 10 ms grid with the input the board applied
        if j > 1 && (~calibrate_y0 || j > n_cal(2))
            [x_hat, P] = Kalman_Filter_Predictor(A, B, C, 0, Q, R, x_hat, P, ...
                u_app(j-1), 0, y_abs(j) - y0, ~jam(j));
        end
        y_hat(j) = C*x_hat;
    end
    if j >= n, break; end

    % decide the input for the next sample(s)
    if j - j_sent >= N_hold
        if j <= n_init
            u_new = 0;
        else
            tic_s = tic;
            xmpc.Plant = A*x_hat + B*u_app(j);      % one-step prediction to k+1
            xmpc.LastMove = u_app(j);
            [u_new, info] = mpcmove(mpcobj, xmpc, [], r(min(j+1,n)));
            solve_ms(j) = 1000*toc(tic_s);
            qp_fail(j) = info.Iterations <= 0;
            if qp_fail(j), u_new = u_app(j); end    % keep the last input
        end
        write(tcp, single(u_new), 'single');
        u_sent(j) = u_new;  j_sent = j;
    end
end
catch err
    clear tcp
    save(base + "_raw.mat", 'y_abs','u_app','miss','en','y_hat','u_sent','t_pc', ...
        'solve_ms','qp_fail','t','r','jam','j','meta','base');
    fprintf(2, 'Run stopped at sample %d of %d: %s\nPartial log saved in %s_raw.mat\n', ...
        j, n, err.message, base);
    rethrow(err);
end
clear tcp                                    % no more packets: motors stop after 0.2 s
meta.y0 = y0;  meta.y0_id = y0_id;  meta.calibrate_y0 = calibrate_y0;
% raw log first, so an error in the analysis below loses nothing
save(base + "_raw.mat", 'y_abs','u_app','miss','en','y_hat','u_sent','t_pc', ...
    'solve_ms','qp_fail','t','r','jam','j','meta','base');


%% Results

y = y_abs - y0;
if calibrate_y0, y0_src = "measured at u = 0 in this run"; else, y0_src = "ID run"; end
fprintf('\nOperating point y0 %.2f deg (%s); ID run value %.2f deg, difference %+.2f deg\n', ...
    rad2deg(y0), y0_src, rad2deg(y0_id), rad2deg(y0 - y0_id));
ok = en(:) >= 0 & ~isnan(y);
ref = (1:n).' > n_init;
k0 = find(jam, 1, 'first');
rmse = @(e) rad2deg(sqrt(mean(e.^2, 'omitnan')));
pre = ref & ~jam;  dj = ref & jam;
fprintf('\nTracking RMSE: before jam %.2f deg, during jam %.2f deg\n', ...
    rmse(r(pre) - y(pre)), rmse(r(dj) - y(dj)));
fprintf('Mean tracking error (r - angle): before jam %.2f deg, during jam %.2f deg\n', ...
    rad2deg(mean(r(pre) - y(pre), 'omitnan')), rad2deg(mean(r(dj) - y(dj), 'omitnan')));
fprintf('Prediction error during jam: RMS %.2f deg\n', rmse(y(dj) - y_hat(dj)));
fprintf('Max |angle - y0| %.1f deg, max |u| %.1f PWM\n', rad2deg(max(abs(y(ref)))), max(abs(u_app(ref))));

% Late replies: a u sent after sample j should be applied at j+1
ks = find(~isnan(u_sent) & (1:n).' < n);
delay = nan(size(ks));
for i = 1:numel(ks)
    jj = find(abs(u_app(ks(i)+1:min(ks(i)+50,n)) - single(u_sent(ks(i)))) < 1e-4, 1, 'first');
    if ~isempty(jj), delay(i) = jj; end
end
fprintf('Replies: %d sent, on time %.0f %%, late %.0f %%, never seen %.0f %% (identical u values count as on time)\n', ...
    numel(ks), 100*mean(delay == 1), 100*mean(delay > 1), 100*mean(isnan(delay)));
fprintf('Delay of late replies: median %.0f, max %.0f samples. Longest gap without a packet: %d samples.\n', ...
    median(delay(delay > 1)), max(delay), max(miss(ref)));
fprintf('MPC solve time: median %.1f ms, max %.1f ms. QP failures: %d\n', ...
    median(solve_ms,'omitnan'), max(solve_ms), nnz(qp_fail));
dt_pc = diff(t_pc(~isnan(t_pc)));
fprintf('PC read interval: median %.1f ms, 90 %% %.1f ms, max %.0f ms (board sends every 10 ms)\n', ...
    1000*median(dt_pc), 1000*prctile(dt_pc, 90), 1000*max(dt_pc));
off = ref & miss >= 20;
fprintf('Motors off (no packet for 20 samples): %d samples, %.1f %% of the run\n', nnz(off), 100*mean(off(ref)));
if any(off)
    fprintf(2, 'Motors stopped during the run: not a valid MPC run.\n');
end
viol = abs(y) > theta_max & ref;
if isempty(k0)
    fprintf('No jam in this run.\n');
elseif any(viol(1:k0-1))
    fprintf('Angle limit broken before the jam.\n');
else
    kv = find(viol & jam, 1, 'first');
    if isempty(kv)
        fprintf('Constraint holdover >= %.1f s (censored).\n', t(n) - t(k0));
    else
        fprintf('Constraint holdover %.2f s.\n', t(kv) - t(k0));
    end
end


%% Save and plot

T = table(t, r, y_abs, y, y_hat, u_app, u_sent, double(jam), miss, en, t_pc, solve_ms, ...
    'VariableNames', {'t_s','r_rad','y_abs_rad','y_rad','y_hat_rad','u_applied','u_sent','jam','missed','en','t_pc_s','solve_ms'});
writetable(T, base + ".csv");
save(base + ".mat", 'T', 'meta');

fig = figure('Color','w','Name',char(model_name + " rig MPC jam test"));
try, theme(fig,'light'); catch, end
tl = tiledlayout(fig, 3, 1, 'TileSpacing','compact');
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
plot(ax, t, rad2deg(r), 'k--', 'DisplayName','Reference');
plot(ax, t, rad2deg(y), 'Color',[0 0.447 0.741], 'DisplayName','Angle (measured, logged)');
plot(ax, t, rad2deg(y_hat), 'Color',[0.85 0.325 0.098], 'DisplayName','Filter estimate');
if ~isempty(k0), xline(ax, t(k0), ':k', 'Jam', 'HandleVisibility','off'); end
yline(ax, rad2deg(theta_max)*[-1 1], ':r', 'HandleVisibility','off');
ylabel(ax, 'Angle - y_0 [deg]'); legend(ax, 'Location','best');
title(ax, sprintf('%s, MPC on PC, seed %d, %s, N_{hold} = %d', model_name, seed, tags(run_jam+1), N_hold));
ax2 = nexttile(tl); grid(ax2,'on'); plot(ax2, t, u_app); ylabel(ax2, 'u applied [PWM]');
ax3 = nexttile(tl); grid(ax3,'on'); plot(ax3, t, miss); ylabel(ax3, 'Samples since packet');
xlabel(tl, 'Time [s]');
try, exportgraphics(fig, base + ".png", 'Resolution', 150); catch, end
fprintf('\nSaved %s.*\n', base);
