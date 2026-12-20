%% plot_rig_paper.m  -  paper figure of the LQG rig jam runs (step 8.5)
% For each model: angle about y0 of the unjammed run and of the jammed run,
% the reference, the filter prediction of the jammed run, the jammed period
% (10-25 s) and the angle limit. Reads the run CSVs in runs/ and saves
% figures/rig_lqg_jam.pdf and .png in this folder.
% Press Run (any current folder). Update the run names below if runs are redone.

clear; close all;
here = fileparts(mfilename('fullpath'));
runs = fullfile(here, 'runs');
out  = fullfile(here, 'figures');
if ~exist(out, 'dir'), mkdir(out); end

% Runs used in the paper (fresh battery, 20 Dec, seed 301, jam 10-25 s)
pairs = { ...
    'ARX1', 'ARX1_nojam_s301_261220_144241', 'ARX1_jam_s301_261220_144538'; ...
    'ARX2', 'ARX2_nojam_s301_261220_145431', 'ARX2_jam_s301_261220_145614'; ...
    'ARX3', 'ARX3_nojam_s301_261220_150157', 'ARX3_jam_s301_261220_150326'};
jam_start = 10;  t_end = 25;  theta_max = 0.3;   % [s], [s], [rad]

c_nom = [0 0.447 0.741];  c_jam = [0.85 0.325 0.098];  c_lim = [0.8 0 0];
lim = rad2deg(theta_max);

fig = figure('Color','w', 'Units','centimeters', 'Position',[2 2 9 11.5]);
try theme(fig, 'light'); catch, end          % MATLAB dark theme: force light
tl = tiledlayout(fig, size(pairs,1), 1, 'TileSpacing','compact', 'Padding','compact');
for i = 1:size(pairs,1)
    A = readtable(fullfile(runs, [pairs{i,2} '.csv']));   % unjammed run
    B = readtable(fullfile(runs, [pairs{i,3} '.csv']));   % jammed run
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'on');
    set(ax, 'Color','w', 'XColor','k', 'YColor','k', 'FontSize',8);
    patch(ax, [jam_start t_end t_end jam_start], [-25 -25 25 25], [0.9 0.9 0.9], ...
        'EdgeColor','none', 'DisplayName','Jammed period');
    plot(ax, [0 t_end],  [lim lim], '--', 'Color',c_lim, 'DisplayName','Angle limit');
    plot(ax, [0 t_end], -[lim lim], '--', 'Color',c_lim, 'HandleVisibility','off');
    stairs(ax, B.t_s, rad2deg(B.r_rad), 'k', 'LineWidth',1, 'DisplayName','Reference');
    plot(ax, A.t_s, rad2deg(A.y_rad), 'Color',c_nom, 'LineWidth',0.5, 'DisplayName','Angle, unjammed run');
    plot(ax, B.t_s, rad2deg(B.y_rad), 'Color',c_jam, 'LineWidth',0.5, 'DisplayName','Angle, jammed run');
    j = B.jam > 0;
    plot(ax, B.t_s(j), rad2deg(B.y_hat_rad(j)), ':', 'Color',c_jam, 'LineWidth',1.5, ...
        'DisplayName','Filter prediction, jammed run');
    xlim(ax, [0 t_end]);  ylim(ax, [-22 22]);
    ylabel(ax, '\theta - y_0 [deg]');
    title(ax, pairs{i,1}, 'Color','k', 'FontWeight','normal');
    if i < size(pairs,1), ax.XTickLabel = []; end
end
xlabel(ax, 'Time [s]');
lg = legend(ax, 'NumColumns',2, 'TextColor','k', 'Color','w', 'EdgeColor','none');
lg.Layout.Tile = 'south';

exportgraphics(fig, fullfile(out, 'rig_lqg_jam.pdf'), 'ContentType','vector');
exportgraphics(fig, fullfile(out, 'rig_lqg_jam.png'), 'Resolution',300);
fprintf('Saved %s (.pdf and .png)\n', fullfile(out, 'rig_lqg_jam'));
