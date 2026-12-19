%% Step 0: collect open-loop I/O data on the rig
% One rig run per press of Run. Set run_part, press Run, look at the
% result, then go on to the next part:
%   1. run_part = "spin"  spin-up check, 15 s: u = 0, +u_amp, 0, -u_amp, 0
%   2. run_part = "id"    identification run, 40 s (RBS, seed 1)
%   3. run_part = "val"   validation run, 40 s (RBS, seed 2: a different signal)
% Each run is saved straight away in this folder as
% openloop_<SPIN|ID|VAL>_<date>_<time>.csv and .mat: the raw log, nothing
% changed. The .mat also records the amplitude and the zero level (meta).
% Older runs are never overwritten.
%
% After "val" the models now in 1_ARX_identification/ are copied to
% 1_ARX_identification/archive/amp<u_amp>/ (SOURCE.txt names their run), so
% they stay next to the new ones. Then run 1_ARX_identification/Run_Bicopter_ARX_Models.mlx
% with data_source = "file": it takes the newest ID and VAL runs from here.
%
% Before the first run: deploy Bicopter_OpenLoop.slx (Task 2 in
% Run_Bicopter_Experiments.mlx) and read the Arduino IP in the Diagnostic
% Viewer. USB unplugged, power switch on battery (green LED).
% KEEP CLEAR OF THE PROPELLERS.

clear; close all; clc;

%% Settings
run_part   = "val";          % "spin" -> "id" -> "val": one rig run per press of Run

IPADRR     = '172.20.10.2';   % Arduino IP, read it in the Diagnostic Viewer
port       = 25000;
zero_level = 90;              % Zero-level PWM in the DEPLOYED Bicopter_OpenLoop.slx
                              % (subsystem Bicopter, Constant "Zero-level"). This script
                              % cannot set it, it only records it: keep the two equal.
u_amp      = 15;              % input levels +-u_amp [PWM]: motor A at zero_level+u, motor B at zero_level-u
battery_V  = NaN;             % measure the battery before each run and fill it in (full 8.4 V, nominal 7.2 V)

Ts        = 0.01;             % [s], set by Bicopter_OpenLoop.slx
N         = 4000;             % samples in the ID and VAL runs (40 s)
u_band    = [0 1/30];         % RBS band as a fraction of the Nyquist frequency: 0 to 1.67 Hz
seed_id   = 1;                % RBS seed, identification run
seed_val  = 2;                % RBS seed, validation run
spin_hold = 3;                % [s] per level in the spin-up check
angle_warn = 40;              % [deg] warn above this (mechanical stop at about 45 deg)

repo     = repo_root();
data_dir = fullfile(repo, '0_Collect_IO_data');        % runs are saved here
model_dir = fullfile(repo, '1_ARX_identification');    % models of the previous run are archived from here

assert(u_amp > 0 && u_amp <= 127, 'u_amp must be 1..127 (sent as int8).');
assert(zero_level - u_amp >= 0 && 2*zero_level <= 255, ...
    'Zero level %g with +-%g leaves the PWM range (the .slx computes PWM B = 2*zero_level - PWM A in uint8).', ...
    zero_level, u_amp);

meta = struct('data_source',"hardware", 'IP',IPADRR, 'N',N, 'Ts',Ts, ...
    'rbs_band',u_band, 'rbs_levels',[-u_amp u_amp], 'u_amp',u_amp, ...
    'pwm_offset',zero_level, 'zero_level',zero_level, 'battery_V',battery_V, ...
    'output_signal',"theta_acc_MA10", ...
    'simulink_model','C:\BICOPTER - TEK4090\Bicopter_Hardware_Experiments\Bicopter_OpenLoop.slx (deployed copy, outside the repo)', ...
    'battery','2 x INR18650H in series (2600 mAh, 3.6 V each): 7.2 V nominal, 8.4 V full', ...
    'ma_filter','10-tap moving average 0.1*ones(1,10) before logging; part of the identified plant', ...
    'script','0_Collect_IO_data/Collect_IO_data.m');

%% Input for this part
switch run_part
    case "spin"
        n_hold = round(spin_hold/Ts);
        o = ones(n_hold, 1);
        u = [0*o; u_amp*o; 0*o; -u_amp*o; 0*o];               % 0, +u_amp, 0, -u_amp, 0
        m = meta;  m.run = "spin-up check";  m.N = numel(u);  m.spin_hold = spin_hold;
        tag = "SPIN";
    case "id"
        rng(seed_id);   u = idinput(N, 'rbs', u_band, [-u_amp u_amp]);
        m = meta;  m.run = "identification";  m.rbs_seed = seed_id;
        tag = "ID";
    case "val"
        rng(seed_val);  u = idinput(N, 'rbs', u_band, [-u_amp u_amp]);
        m = meta;  m.run = "validation";  m.rbs_seed = seed_val;
        tag = "VAL";
    otherwise
        error('run_part must be "spin", "id" or "val".');
end

%% Run on the rig and save the raw log at once
fprintf('Part "%s": %d samples (%.0f s), u = +-%g PWM around zero level %g.\n', ...
    run_part, numel(u), numel(u)*Ts, u_amp, zero_level);
fprintf('KEEP CLEAR OF THE PROPELLERS. Connecting to %s ...\n', IPADRR);
[y, en] = run_openloop(IPADRR, port, u);
file_run = save_run(data_dir, tag, u, y, en, Ts, m); %#ok<NASGU> path of the saved .mat

%% Quick look
[u_app, AL] = applied_input(u, en);
y_deg = y(:) * 180/pi;
t = (0:numel(y_deg)-1).' * Ts;
fprintf('Angle during the run: %.1f to %.1f deg, mean %.1f deg. %d dropout(s).\n', ...
    min(y_deg(1:AL.last)), max(y_deg(1:AL.last)), mean(y_deg(1:AL.last)), AL.dropouts);
if max(abs(y_deg(1:AL.last))) > angle_warn
    warning('The angle went beyond %g deg. Check that the arm did not hit the stop; if it did, lower u_amp.', angle_warn);
end
figure('Name', sprintf('Rig run: %s', tag));
tiledlayout(2, 1, 'TileSpacing', 'compact');
nexttile; plot(t, y_deg); grid on; ylabel('\theta [deg]');
title(sprintf('%s run, u = \\pm%g around zero level %g', tag, u_amp, zero_level));
nexttile; stairs(t, u_app); grid on; ylabel('u [PWM]'); xlabel('t [s]');

switch run_part
    case "spin"
        spin_check(y_deg, n_hold, u_amp, zero_level);
        fprintf('\nIf both sides moved: set run_part = "id" and press Run.\n');
    case "id"
        fprintf(['\nNext: set run_part = "val" and press Run. Let the arm settle a few seconds first.\n' ...
            'If the Arduino does not answer, power-cycle the rig and wait for the IP.\n']);
    case "val"
        archive_models(model_dir, data_dir);
        fprintf(['\nDone. Next: open 1_ARX_identification/Run_Bicopter_ARX_Models.mlx, keep ' ...
            'data_source = "file" and press Run.\nIt uses the newest ID and VAL runs in %s.\n'], data_dir);
end


%% Local functions
function [y, en] = run_openloop(ip, port, u)
% Same TCP protocol as Task 3 of Run_Bicopter_Experiments.mlx: send the whole
% input as int8, the Arduino runs it (one sample per 10 ms) and then streams
% the logged [y en] pairs back.
    n   = numel(u);
    tcp = tcpclient(ip, port, 'Timeout', 60);
    write(tcp, 0, 'int8');
    pause(1);
    write(tcp, u, 'int8');
    flush(tcp);
    done = 0;
    while done == 0                    % Arduino streams [y en] pairs until the test ends
        dat  = read(tcp, 2, 'double');
        done = dat(2);
    end
    D  = read(tcp, 2*n, 'double');
    y  = D(1:2:end).';
    en = D(2:2:end).';
    clear tcp
end

function file_mat = save_run(folder, tag, u, y, en, Ts, meta)
% Writes the raw run to <folder>/openloop_<tag>_<time>.csv and .mat.
    if ~isfolder(folder), mkdir(folder); end
    stamp = string(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    base  = fullfile(folder, "openloop_" + tag + "_" + stamp);
    u = u(:); y = y(:); en = en(:);
    assert(numel(u) == numel(y), 'Got %d output samples for %d input samples.', numel(y), numel(u));
    k = (0:numel(y)-1).';
    writetable(table(k, k*Ts, u, y, en, 'VariableNames', {'k','t_s','u','y_rad','en'}), base + ".csv");
    meta.saved = stamp;
    save(base + ".mat", 'u', 'y', 'en', 'Ts', 'meta');
    file_mat = base + ".mat";
    fprintf('Saved raw run: %s (.csv and .mat)\n', base);
end

function [u_app, AL] = applied_input(u, en)
% Input applied by the rig at each logged step (same as in step 1).
% en = 1: the next input sample. en = 0: motors off, taken as u = 0.
    u = u(:);  en = en(:) ~= 0;  n = numel(u);
    assert(numel(en) == n, 'en and u have different lengths.');
    if all(en)
        warning('en is 1 for the whole log. Assuming the usual 1-sample offset.');
        en = [true(n-1, 1); false];
    end
    if ~en(end)
        c = n - sum(en);
    else
        c = 1;
        warning('Run did not reach the end of the input. Assuming the usual 1-sample offset.');
    end
    idx = c + cumsum(en);
    assert(c >= 1 && max(idx(en)) <= n, 'Cannot line up input and output. Check the run.');
    u_app = zeros(n, 1);
    u_app(en) = u(idx(en));
    AL.c = c;
    AL.last = find(en, 1, 'last');
    AL.dropouts = nnz(~en(1:AL.last));
    if AL.dropouts > 0
        warning('%d step(s) without a new input sample (motors off for 10 ms each).', AL.dropouts);
    end
end

function spin_check(y_deg, n_hold, u_amp, zero_level)
% Angle change at u = +u_amp and u = -u_amp (mean of the last half of each
% hold) against the u = 0 holds on either side. If a motor stalls at
% PWM zero_level - u_amp, the arm hardly moves on that side.
    seg = @(i) (i-1)*n_hold + (round(n_hold/2):n_hold);
    lvl = @(i) mean(y_deg(seg(i)));
    d_plus  = lvl(2) - (lvl(1) + lvl(3))/2;
    d_minus = lvl(4) - (lvl(3) + lvl(5))/2;
    fprintf('\nSpin-up check, zero level %g PWM:\n', zero_level);
    fprintf('  u = +%g (motor A at PWM %g, motor B at %g): angle change %+.1f deg\n', ...
        u_amp, zero_level + u_amp, zero_level - u_amp, d_plus);
    fprintf('  u = -%g (motor A at PWM %g, motor B at %g): angle change %+.1f deg\n', ...
        u_amp, zero_level - u_amp, zero_level + u_amp, d_minus);
    r = min(abs([d_plus d_minus])) / max(abs([d_plus d_minus]));
    if sign(d_plus) == sign(d_minus) || r < 0.5
        warning(['The two sides respond very differently (ratio %.2f). A motor may not spin up ' ...
            'at PWM %g. Raise the zero level (in the .slx and here) or lower u_amp, then run ' ...
            'the check again.'], r, zero_level - u_amp);
    else
        fprintf('  Both sides respond (ratio %.2f, 1 = equal): OK for the long runs.\n', r);
    end
end

function archive_models(model_dir, data_dir)
% Copies the models now in 1_ARX_identification (ARX*.mat, ARX*.csv) to
% archive/amp<u_amp>/ before step 1 replaces them with models of the new
% runs. Short folder names on purpose: Windows (and git) fail on paths
% longer than 260 characters. SOURCE.txt in the folder names the ID run.
% If amp<u_amp>/ holds another run already, the date of the run is added.
    f1 = fullfile(model_dir, 'ARX1.mat');
    if ~isfile(f1), return; end
    P = load(f1, 'info');
    if ~isfield(P, 'info') || ~isfield(P.info, 'file_id')
        warning('ARX1.mat has no info.file_id; models not archived. Copy them by hand if you want to keep them.');
        return
    end
    old_run = regexprep(char(P.info.file_id), '^.*[\\/]|\.mat$', '');   % ID run file name, no folder or .mat
    amp = NaN;
    f_old = [string(fullfile(data_dir, [old_run '.mat'])), ...
             string(fullfile(data_dir, 'archive', [old_run '.mat']))];   % the run may have been moved to archive/
    f_old = f_old(isfile(f_old));
    if ~isempty(f_old)
        R = load(f_old(1), 'u');
        amp = max(abs(R.u));
    end
    name = sprintf('amp%g', amp);
    dest = fullfile(model_dir, 'archive', name);
    if isfolder(dest)
        src = fullfile(dest, 'SOURCE.txt');
        if isfile(src) && contains(fileread(src), old_run)
            fprintf('Models of %s are already in %s\n', old_run, dest);
            return
        end
        stamp = regexp(old_run, '\d{8}', 'match', 'once');    % date of the run, yyyyMMdd
        dest = fullfile(model_dir, 'archive', [name '_' stamp]);
        if isfolder(dest)
            fprintf('%s exists already; models not archived again.\n', dest);
            return
        end
    end
    mkdir(dest);
    L = [dir(fullfile(model_dir, 'ARX*.mat')); dir(fullfile(model_dir, 'ARX*.csv'))];
    for i = 1:numel(L)
        copyfile(fullfile(L(i).folder, L(i).name), dest);
    end
    fid = fopen(fullfile(dest, 'SOURCE.txt'), 'w');
    fprintf(fid, 'Models identified from %s (RBS +-%g), archived %s.\n', old_run, amp, ...
        string(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
    fclose(fid);
    fprintf('Models of the previous run (%s) copied to %s\n', old_run, dest);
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
