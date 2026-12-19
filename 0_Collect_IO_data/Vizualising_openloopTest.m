%% Open-loop test: input-output data
% Plots the logged open-loop experiments (openloop_*.csv) in the same layout
% as plot(iddata): output on top, input below, shared time axis.
%
% CSV columns: k sample index, t_s time [s], u input [PWM counts around the
% zero level], y_rad output angle [rad], en enable flag.

clear; close all;

dataDir = fileparts(mfilename('fullpath'));   % folder holding the openloop_*.csv files (this script's folder)
if isempty(dataDir)
    dataDir = pwd;
end
files = dir(fullfile(dataDir, 'openloop_*.csv'));
for i = 1:numel(files)
    fprintf('%d %s\n', i, files(i).name);
end

%% Plot every logged run
% Use plot_io(file, tMax=20) to show only the first 20 s,
% or plot_io(file, save=true) to write a PNG next to each CSV.
for i = 1:numel(files)
    plot_io(fullfile(files(i).folder, files(i).name));
end


%% Local functions
function [t, u, y] = load_io(path, onlyEnabled)
% Return t, u, y from a logged open-loop CSV.
    d = readtable(path);
    if onlyEnabled
        d = d(d.en == 1, :);
    end
    t = d.t_s;
    u = d.u;
    y = d.y_rad;
end

function fig = plot_io(path, opts)
% Plot output (top) and input (bottom) like plot(iddata).
    arguments
        path {mustBeTextScalar}
        opts.tMax double = []
        opts.onlyEnabled (1,1) logical = true
        opts.save (1,1) logical = false
    end

    % Colours close to MATLAB's dark theme
    BG   = [20 20 20]/255;     % figure and axes background
    FG   = [217 217 217]/255;  % text, ticks, axis lines
    LINE = [31 143 255]/255;   % signal colour

    [t, u, y] = load_io(path, opts.onlyEnabled);
    if ~isempty(opts.tMax)
        keep = t <= opts.tMax;
        t = t(keep); u = u(keep); y = y(keep);
    end
    [folder, name] = fileparts(path);

    fig = figure('Color', BG, 'Position', [100 100 800 450], 'Name', name);
    tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'tight', 'Padding', 'compact');

    axY = nexttile(tl);
    plot(axY, t, y, 'Color', LINE, 'LineWidth', 0.8);
    ylabel(axY, 'y (rad)');
    title(axY, name, 'Color', [140 140 140]/255, 'FontSize', 9, ...
        'FontWeight', 'normal', 'Interpreter', 'none');
    ylim(axY, [min(0, min(y)), inf]);
    axY.XTickLabel = {};

    axU = nexttile(tl);
    stairs(axU, t, u, 'Color', LINE, 'LineWidth', 0.8);   % zero-order hold, as applied to the motors
    ylabel(axU, 'u (PWM)');
    xlabel(axU, 'Time (seconds)');
    ylim(axU, [min(u) - 1, max(u) + 1]);

    linkaxes([axY axU], 'x');
    xlim(axU, [t(1) t(end)]);

    for ax = [axY axU]
        set(ax, 'Color', BG, 'XColor', FG, 'YColor', FG, ...
            'TickDir', 'in', 'Box', 'on', 'LineWidth', 0.6);
    end

    title(tl, 'Input-Output Data', 'Color', FG, 'FontWeight', 'bold');
    ylabel(tl, 'Amplitude', 'Color', FG);

    if opts.save
        out = fullfile(folder, name + ".png");
        exportgraphics(fig, out, 'Resolution', 150, 'BackgroundColor', BG);
        fprintf('saved %s\n', name + ".png");
    end
end
