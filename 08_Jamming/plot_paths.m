%% Step 8: reference path and actual angle, jammed and unjammed
% For one seed: the reference path (reference_path.m) and the true angle of
% the arm for ARX1-ARX3 with LQG and MPC, without jamming and with the angle
% jammed from jam_start to the end. Plant ARX1, rig noise, same noise and
% path for every panel, so the only difference between the two lines in a
% panel is the jam (before the jam the two runs are identical, so only the
% unjammed line is drawn there). The dotted line is the jammed filter's
% estimate (what the controller believes during the jam).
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
lim_deg  = rad2deg(theta_max);
y_lim    = [-20 20];             % [deg] a little beyond the +-17.2 deg limit
rm = @(e) rad2deg(sqrt(mean(e.^2)));

fig = figure('Color','w','Name',sprintf('Paths, seed %d', seed), ...
    'Position',[100 100 1100 800]);
try, theme(fig,'light'); catch, end
tl = tiledlayout(fig, numel(models), numel(controllers), ...
    'TileSpacing','compact', 'Padding','compact');

axs = gobjects(numel(models), numel(controllers));
for m = 1:numel(models)
    for c = 1:numel(controllers)
        ax = nexttile(tl); axs(m,c) = ax;
        hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        set(ax, 'FontSize',9, 'Layer','top');
        f = S(m,c).free;  j = S(m,c).jam;
        k0 = find(~j.measurement_available, 1, 'first');
        if isempty(k0), k0 = numel(j.t) + 1; end

        % Grey band for the jammed period
        h_jam = patch(ax, [j.t(min(k0,end)) j.t(end) j.t(end) j.t(min(k0,end))], ...
            [y_lim(1) y_lim(1) y_lim(2) y_lim(2)], [0.92 0.92 0.92], ...
            'EdgeColor','none');

        % Angle limit
        h_lim = yline(ax, lim_deg*[-1 1], '--', 'Color',[0.8 0 0], 'LineWidth',0.8);

        % Before the jam the two runs are identical (same seed, same noise),
        % so the jammed run and its filter estimate are drawn from the jam on.
        y_jam = rad2deg(j.y_true);  y_jam(1:max(k0-2,0)) = NaN;
        y_est = rad2deg(j.y_est);   y_est(1:k0-1) = NaN;

        h_ref  = stairs(ax, f.t, rad2deg(f.r), 'Color',col_ref, 'LineWidth',1.2);
        h_free = plot(ax, f.t, rad2deg(f.y_true), 'Color',col_free, 'LineWidth',1.0);
        h_j    = plot(ax, j.t, y_jam, 'Color',col_jam, 'LineWidth',1.0);
        h_est  = plot(ax, j.t, y_est, ':', 'Color',col_jam, 'LineWidth',1.4);

        ylim(ax, y_lim);  xlim(ax, [f.t(1) f.t(end)]);
        yticks(ax, -15:5:15);

        title(ax, sprintf('%s, %s', models{m}, controllers{c}), ...
            'FontWeight','bold', 'FontSize',10);
        text(ax, 0.99, 0.97, sprintf('RMSE %.2f deg unjammed, %.2f deg jammed', ...
            rm(f.tracking_error), rm(j.tracking_error)), ...
            'Units','normalized', 'HorizontalAlignment','right', ...
            'VerticalAlignment','top', 'FontSize',8, ...
            'BackgroundColor','w', 'EdgeColor',[0.7 0.7 0.7], 'Margin',1);
        if c == 1, ylabel(ax, '\theta - \theta_0 [deg]'); end
        if m == numel(models), xlabel(ax, 'Time [s]'); else, xticklabels(ax, {}); end
        if c > 1, yticklabels(ax, {}); end

        if m == 1 && c == 1
            H = [h_ref h_free h_j h_est h_jam h_lim(1)];
            L = {'Reference', 'Angle, unjammed', 'Angle, jammed', ...
                'Filter estimate while jammed', 'Jammed period', ...
                sprintf('Angle limit \\pm%.1f deg', lim_deg)};
        end
    end
end
linkaxes(axs, 'xy');

lg = legend(axs(1,1), H, L, 'Orientation','horizontal', 'FontSize',9, ...
    'NumColumns',3);
try
    lg.Layout.Tile = 'south';           % one shared legend under the panels
catch
    lg.Location = 'southoutside';       % older MATLAB
end

title(tl, sprintf('Seed %d, plant ARX1, angle jammed from %g s', seed, jam_start), ...
    'FontSize',11, 'FontWeight','bold');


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
