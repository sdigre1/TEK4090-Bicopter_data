%% Step 8: reference path and actual angle, jammed and unjammed
% For one seed: the reference path (reference_path.m) and the true angle of
% the arm for ARX1-ARX3 with LQG and MPC, without jamming and with the angle
% jammed from jam_start to the end. Plant ARX1, rig noise, same noise and
% path for every panel, so the only difference between the two lines in a
% panel is the jam. The dotted line is the jammed filter's estimate (what the
% controller believes during the jam).
% Simulates 12 runs (about a minute, MPC is the slow part).
% Saves figures/paths_seed<seed>.png/.pdf.

%% Initialization

clear;
clc;
close all;

addpath(repo_root());
root = setup_paths();


%% Settings

seed        = 301;              % any seed; 301-330 are the ones in steps 7-10
jam_start   = 5;                % [s]
models      = {'ARX1','ARX2','ARX3'};
controllers = {'LQG','MPC'};
theta_max   = 0.3;              % [rad] angle limit, for the dotted red lines


%% Simulate

S = struct();
for m = 1:numel(models)
    for c = 1:numel(controllers)
        fprintf('%s with %s, seed %d\n', controllers{c}, models{m}, seed);
        S(m,c).free = simulate_closed_loop(models{m}, controllers{c}, Inf, seed);
        S(m,c).jam  = simulate_closed_loop(models{m}, controllers{c}, jam_start, seed);
    end
end


%% Plot

col_ref  = [0 0 0];
col_free = [0 0.447 0.741];      % unjammed
col_jam  = [0.85 0.325 0.098];   % jammed

fig = figure('Color','w','Name',sprintf('Paths, seed %d', seed), ...
    'Position',[100 100 1100 750]);
try, theme(fig,'light'); catch, end
tl = tiledlayout(fig, numel(models), numel(controllers), ...
    'TileSpacing','compact', 'Padding','compact');

for m = 1:numel(models)
    for c = 1:numel(controllers)
        ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
        f = S(m,c).free;  j = S(m,c).jam;
        k0 = find(~j.measurement_available, 1, 'first');
        if ~isempty(k0)
            patch(ax, [j.t(k0) j.t(end) j.t(end) j.t(k0)], ...
                rad2deg(theta_max)*[-1 -1 1 1]*1.25, [0.93 0.93 0.93], ...
                'EdgeColor','none', 'HandleVisibility','off');
        end
        stairs(ax, f.t, rad2deg(f.r), '--', 'Color',col_ref, 'LineWidth',1, ...
            'DisplayName','Reference');
        plot(ax, f.t, rad2deg(f.y_true), 'Color',col_free, 'LineWidth',1, ...
            'DisplayName','Angle, unjammed');
        plot(ax, j.t, rad2deg(j.y_true), 'Color',col_jam, 'LineWidth',1, ...
            'DisplayName','Angle, jammed');
        plot(ax, j.t, rad2deg(j.y_est), ':', 'Color',col_jam, 'LineWidth',1, ...
            'DisplayName','Jammed filter estimate');
        yline(ax, rad2deg(theta_max)*[-1 1], ':r', 'HandleVisibility','off');
        ylim(ax, rad2deg(theta_max)*[-1 1]*1.2);
        xlim(ax, [f.t(1) f.t(end)]);
        rm = @(e) rad2deg(sqrt(mean(e.^2)));
        title(ax, sprintf('%s, %s: tracking RMSE %.2f deg unjammed, %.2f deg jammed', ...
            models{m}, controllers{c}, rm(f.tracking_error), rm(j.tracking_error)), ...
            'FontWeight','normal');
        if c == 1, ylabel(ax, 'Angle - y_0 [deg]'); end
        if m == numel(models), xlabel(ax, 'Time [s]'); end
        if m == 1 && c == 1
            legend(ax, 'Location','southwest', 'NumColumns',2);
        end
    end
end
title(tl, sprintf(['Seed %d: reference and true angle, plant ARX1. ' ...
    'Grey: jammed from %g s (controller sees no angle). Red dotted: angle limit.'], ...
    seed, jam_start));


%% Save

out = fullfile(root, '08_Jamming', 'figures');
if ~isfolder(out), mkdir(out); end
base = fullfile(out, sprintf('paths_seed%d', seed));
try
    exportgraphics(fig, [base '.png'], 'Resolution', 200);
    exportgraphics(fig, [base '.pdf'], 'ContentType', 'vector');
    fprintf('Saved %s.png/.pdf\n', base);
catch err
    warning('plot_paths:save', 'Figure not saved: %s', err.message);
end


%% Local functions
function root = repo_root()
% Repo root: the folder that holds setup_paths.m.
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
            if ~isempty(d) && isfile(fullfile(d, 'setup_paths.m'))
                root = d;
                return
            end
            d = fileparts(d);
        end
    end
    error(['Cannot find the repo (the folder with setup_paths.m). Open the ' ...
        'script from the repo, or make the repo root the current folder.']);
end
