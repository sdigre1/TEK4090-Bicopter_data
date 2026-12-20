%% Step 10: holdover against model quality, over the whole model ladder
% Propagates the identification uncertainty: every model in
% 01_ARX_identification/ARX_ladder.mat (ARX1 + 10 noise levels x 5
% identification seeds = 51 models, fit vs ARX1 from 100 % down to ~30 %)
% runs the closed loop with ARX1 as the true plant, jammed from jam_start
% with the model-based predictor, and as an unjammed twin (same seed). The
% spread over identification seeds and noise seeds is the uncertainty of each
% measure.
% Measures per run: estimation error during the jam, drift from the twin
% (calculate_drift_holdover.m), constraint holdover (calculate_holdover_time.m)
% and whether the twin also broke a limit after jam_start (then the failure
% is not caused by the jam).
% LQG only by default (about 2 min). MPC takes about 40 times longer: add it to
% controllers and use fewer seeds.
% Results go to 10_Holdover_time_uncertainty/results/ladder_holdover*.

%% Initialization

clear;
clc;
close all;

addpath(repo_root());
root = setup_paths();


%% Settings

controllers = {'LQG', 'MPC'};          % {'LQG','MPC'} for both (slow)
seeds       = 301:310;
jam_start   = 5;
delta_deg   = [1 2 4];          % drift thresholds


%% Ladder

L = load(fullfile(root,'01_ARX_identification','ARX_ladder.mat'));
ladder = L.ladder;
nm = numel(ladder);
fprintf('%d models in the ladder, %d controller(s), %d seeds: %d runs (x2 with twins).\n', ...
    nm, numel(controllers), numel(seeds), nm*numel(controllers)*numel(seeds));


%% Run

results = table();

for c = 1:numel(controllers)

    for i = 1:nm

        mdl = ladder(i);
        mdl.name = sprintf('L%02d_%gx_s%d', i, mdl.noise_factor, mdl.noise_seed);
        fprintf('%s %s (fit %.0f %%, DC %.2f)\n', controllers{c}, mdl.name, mdl.fit_ref_sim, mdl.dc_ratio);

        for s = 1:numel(seeds)

            Seed = seeds(s);

            sim_ref = simulate_closed_loop(mdl, controllers{c}, Inf, Seed);
            sim     = simulate_closed_loop(mdl, controllers{c}, jam_start, Seed);

            [holdover_time, status] = calculate_holdover_time(sim);
            [T_drift, drift_censored, drift] = calculate_drift_holdover( ...
                sim, sim_ref, deg2rad(delta_deg));

            jam = ~sim.measurement_available;
            k0  = find(jam, 1, 'first');
            fail_ref = sim_ref.angle_violation | sim_ref.input_violation | ...
                sim_ref.numerical_failure | sim_ref.solver_failure;

            row = table( ...
                string(controllers{c}), string(mdl.name), i, mdl.noise_factor, mdl.noise_seed, ...
                mdl.fit_ref_sim, mdl.fit_val_sim, mdl.dc_ratio, Seed, ...
                rad2deg(sqrt(mean(sim_ref.tracking_error.^2))), ...
                rad2deg(sqrt(mean(sim.tracking_error.^2))), ...
                rad2deg(sqrt(mean(sim.estimation_error(jam).^2))), ...
                rad2deg(max(abs(sim_ref.y_true))), rad2deg(max(abs(sim.y_true))), ...
                holdover_time, status, any(fail_ref(k0:end)), any(fail_ref(1:k0-1)), ...
                rad2deg(max(drift)), T_drift(:).', drift_censored(:).', ...
                'VariableNames', {'Controller','Model','Ladder_index','Noise_factor','Ident_seed', ...
                'Fit_vs_ARX1_pct','Fit_VAL_pct','DC_ratio','Seed', ...
                'RMSE_tracking_unjammed_deg','RMSE_tracking_jammed_deg','RMSE_estimation_jam_deg', ...
                'Max_angle_unjammed_deg','Max_angle_jammed_deg', ...
                'Holdover_time_s','Status','Twin_fails_after_jam','Twin_fails_before_jam', ...
                'Max_drift_deg','T_drift_s','T_drift_censored'});

            results = [results; row]; %#ok<AGROW>

        end

    end

end


%% Summary per noise level and controller

% Compare jammed and twin only on runs that were within limits up to the jam
% (identical before the jam, so a run that failed before counts for neither)
results.Clean_at_jam = results.Status ~= "Failed before jamming";
results.Jam_failure = results.Status == "Failed during jamming";
results.Twin_failure = results.Clean_at_jam & results.Twin_fails_after_jam;
results.Jam_caused_failure = results.Jam_failure & ~results.Twin_fails_after_jam;
results.Jam_prevented_failure = results.Twin_failure & ~results.Jam_failure;

[G, Controller, Noise_factor] = findgroups(results.Controller, results.Noise_factor);
summary = table(Controller, Noise_factor);
summary.Mean_fit_pct      = splitapply(@mean, results.Fit_vs_ARX1_pct, G);
summary.Mean_DC_ratio     = splitapply(@mean, results.DC_ratio, G);
summary.RMSE_unjammed_deg = splitapply(@mean, results.RMSE_tracking_unjammed_deg, G);
summary.Est_jam_mean_deg  = splitapply(@mean, results.RMSE_estimation_jam_deg, G);
summary.Est_jam_p05_deg   = splitapply(@(x) prctile(x,5), results.RMSE_estimation_jam_deg, G);
summary.Est_jam_p95_deg   = splitapply(@(x) prctile(x,95), results.RMSE_estimation_jam_deg, G);
summary.Max_drift_median_deg = splitapply(@median, results.Max_drift_deg, G);
summary.Max_angle_jam_deg = splitapply(@max, results.Max_angle_jammed_deg, G);
summary.Runs              = splitapply(@numel, results.Seed, G);
summary.Fail_before_jam   = splitapply(@sum, results.Status == "Failed before jamming", G);
summary.Clean_at_jam      = splitapply(@sum, results.Clean_at_jam, G);
summary.Fail_in_jam       = splitapply(@sum, results.Jam_failure, G);
summary.Twin_fail_after_jam = splitapply(@sum, results.Twin_failure, G);
summary.Jam_caused        = splitapply(@sum, results.Jam_caused_failure, G);
summary.Jam_prevented     = splitapply(@sum, results.Jam_prevented_failure, G);
summary.Median_T_constraint_s = splitapply(@(x) median(x,'omitnan'), results.Holdover_time_s, G);
for k = 1:numel(delta_deg)
    summary.(sprintf('Median_T_drift_%gdeg_s', delta_deg(k))) = ...
        splitapply(@median, results.T_drift_s(:,k), G);
end

% Per model (mean over noise seeds), for the scatter plots
[Gm, Cm, Mm] = findgroups(results.Controller, results.Model);
per_model = table(Cm, Mm, 'VariableNames', {'Controller','Model'});
per_model.Fit_vs_ARX1_pct = splitapply(@mean, results.Fit_vs_ARX1_pct, Gm);
per_model.DC_ratio        = splitapply(@mean, results.DC_ratio, Gm);
per_model.Est_jam_deg     = splitapply(@mean, results.RMSE_estimation_jam_deg, Gm);
per_model.Est_jam_sd_deg  = splitapply(@std, results.RMSE_estimation_jam_deg, Gm);
per_model.Max_drift_deg   = splitapply(@mean, results.Max_drift_deg, Gm);
per_model.Jam_failures    = splitapply(@sum, results.Jam_failure, Gm);


%% Display

disp('========== HOLDOVER OVER THE MODEL LADDER (plant ARX1, predictor, jam from 5 s) ==========');
disp(summary);
for c = 1:numel(controllers)
    pm = per_model(per_model.Controller == controllers{c}, :);
    R1 = corrcoef(pm.Fit_vs_ARX1_pct, pm.Est_jam_deg);
    R2 = corrcoef(abs(pm.DC_ratio - 1), pm.Est_jam_deg);
    fprintf('%s: correlation of estimation error in the jam with fit %.2f, with |DC ratio - 1| %.2f (%d models)\n', ...
        controllers{c}, R1(1,2), R2(1,2), height(pm));
end


%% Plot

results_dir = fullfile(root,'10_Holdover_time_uncertainty','results');
if ~isfolder(results_dir), mkdir(results_dir); end

fig = figure('Color','w','Name','Holdover over the model ladder');
try, theme(fig,'light'); catch, end
tl = tiledlayout(fig, 1, 3, 'TileSpacing','compact');
colours = [0.85 0.325 0.098; 0 0.447 0.741];   % LQG, MPC
cols = containers.Map({'LQG','MPC'}, {colours(1,:), colours(2,:)});

ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
for c = 1:numel(controllers)
    pm = per_model(per_model.Controller == controllers{c}, :);
    errorbar(ax, pm.Fit_vs_ARX1_pct, pm.Est_jam_deg, pm.Est_jam_sd_deg, 'o', ...
        'Color', cols(controllers{c}), 'MarkerFaceColor', cols(controllers{c}), ...
        'MarkerSize', 4, 'DisplayName', controllers{c});
end
xlabel(ax, 'Fit vs ARX1 [%]'); ylabel(ax, 'Estimation error in jam [deg]');
set(ax, 'XDir', 'reverse'); legend(ax, 'Location', 'northwest');
title(ax, 'Estimate during the jam');

ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
for c = 1:numel(controllers)
    pm = per_model(per_model.Controller == controllers{c}, :);
    plot(ax, pm.DC_ratio, pm.Est_jam_deg, 'o', 'Color', cols(controllers{c}), ...
        'MarkerFaceColor', cols(controllers{c}), 'MarkerSize', 4, 'DisplayName', controllers{c});
end
xlabel(ax, 'DC gain ratio vs ARX1'); ylabel(ax, 'Estimation error in jam [deg]');
title(ax, 'Against the gain error');

ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
for c = 1:numel(controllers)
    sm = summary(summary.Controller == controllers{c}, :);
    plot(ax, sm.Mean_fit_pct, 100*sm.Fail_before_jam./sm.Runs, ':s', 'Color', [0.4 0.4 0.4], ...
        'MarkerSize', 4, 'DisplayName', [controllers{c} ' broken before 5 s (both)']);
    plot(ax, sm.Mean_fit_pct, 100*sm.Fail_in_jam./sm.Runs, '-o', 'Color', cols(controllers{c}), ...
        'MarkerFaceColor', cols(controllers{c}), 'MarkerSize', 4, 'DisplayName', [controllers{c} ' jammed']);
    plot(ax, sm.Mean_fit_pct, 100*sm.Twin_fail_after_jam./sm.Runs, '--', 'Color', cols(controllers{c}), ...
        'DisplayName', [controllers{c} ' unjammed twin']);
end
xlabel(ax, 'Fit vs ARX1 [%]'); ylabel(ax, 'Runs with a limit broken [%]');
set(ax, 'XDir', 'reverse'); legend(ax, 'Location', 'northwest');
title(ax, 'Constraint failures');

try
    exportgraphics(fig, fullfile(results_dir, 'ladder_holdover.png'), 'Resolution', 200);
catch err
    warning('run_ladder_holdover:plot', 'Figure not saved: %s', err.message);
end


%% Save

filename = fullfile(results_dir, 'ladder_holdover');
writetable(results, [filename '_runs.csv']);
save([filename '.mat'], 'results', 'summary', 'per_model', 'controllers', 'seeds', ...
    'jam_start', 'delta_deg');
fprintf('\nResults saved in:\n%s\n', results_dir);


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
