%% Step 9: model-based holdover against a baseline estimator
% Same models, controllers, seeds, noise and jam (5 s to the end) as step 8.
% Each run is simulated three times with the same noise draws:
%   twin       no jamming (reference for the drift)
%   predictor  jammed, Kalman filter predicts with the model (model-based
%              holdover, 04_Kalman_Filter/Kalman_Filter_Predictor.m)
%   hold       jammed, baseline: the filter keeps getting the last valid
%              measurement as if it were new (simulate_closed_loop.m,
%              estimator "hold")
% Holdover is measured as in step 8: calculate_holdover_time.m (angle/input
% limit or solver failure) and calculate_drift_holdover.m (jammed angle more
% than delta from the twin). Runtime about 1.5 x step 8.
% Results go to 09_Holdover_and_baseline/results/baseline_comparison*.

%% Initialization

clear;
clc;
close all;


%% Paths: step folders (Kalman filter, MPC, LQG, holdover time)

addpath(repo_root());   % any current folder works (see repo_root at the end)

root = setup_paths();


%% Settings

models = {'ARX1','ARX2','ARX3'};

controllers = {'MPC','LQG'};

estimators = ["predictor" "hold"];

jam_start = 5;

seeds = 301:330;

delta_deg = [1 2 3 4 6];   % drift thresholds, as in step 8


%% Run experiments

results = table();

drift_first_seed = cell(length(models), length(controllers), length(estimators));

sims_first_seed = cell(length(models), length(controllers), length(estimators) + 1);

for m = 1:length(models)

    for c = 1:length(controllers)

        for s = 1:length(seeds)

            model_name = models{m};

            controller_type = controllers{c};

            Seed = seeds(s);

            fprintf('\nRunning %s with %s, seed %d\n', ...
                controller_type,model_name,Seed);


            %% Unjammed twin

            sim_ref = simulate_closed_loop( ...
                model_name, controller_type, Inf, Seed);

            RMSE_tracking_unjammed = rad2deg( ...
                sqrt(mean(sim_ref.tracking_error.^2)));

            if s == 1

                sims_first_seed{m,c,end} = sim_ref;

            end


            %% Jammed runs, one per estimator

            for e = 1:length(estimators)

                sim = simulate_closed_loop( ...
                    model_name, controller_type, jam_start, Seed, estimators(e));

                [holdover_time,status] = calculate_holdover_time(sim);

                [T_drift, drift_censored, drift] = calculate_drift_holdover( ...
                    sim, sim_ref, deg2rad(delta_deg));

                if s == 1

                    sims_first_seed{m,c,e} = sim;

                    drift_first_seed{m,c,e} = drift;

                end

                jam = ~sim.measurement_available;

                row = table( ...
                    string(model_name), ...
                    string(controller_type), ...
                    estimators(e), ...
                    Seed, ...
                    rad2deg(sqrt(mean(sim.tracking_error.^2))), ...
                    RMSE_tracking_unjammed, ...
                    rad2deg(sqrt(mean(sim.estimation_error(jam).^2))), ...
                    rad2deg(max(abs(sim.y_true))), ...
                    max(abs(sim.u)), ...
                    sum(sim.angle_violation), ...
                    sum(sim.input_violation), ...
                    sum(sim.solver_failure), ...
                    holdover_time, ...
                    status, ...
                    rad2deg(max(drift)), ...
                    T_drift(:).', ...
                    drift_censored(:).', ...
                    'VariableNames',{ ...
                    'Model', ...
                    'Controller', ...
                    'Estimator', ...
                    'Seed', ...
                    'RMSE_tracking_deg', ...
                    'RMSE_tracking_unjammed_deg', ...
                    'RMSE_estimation_jam_deg', ...
                    'Max_angle_deg', ...
                    'Max_control', ...
                    'Angle_violations', ...
                    'Input_violations', ...
                    'Solver_failures', ...
                    'Holdover_time_s', ...
                    'Status', ...
                    'Max_drift_deg', ...
                    'T_drift_s', ...
                    'T_drift_censored'});

                results = [results; row]; %#ok<AGROW>

            end

        end

    end

end


%% Summary per model, controller and estimator

[G,Model,Controller,Estimator] = findgroups( ...
    results.Model,results.Controller,results.Estimator);

summary = table(Model,Controller,Estimator);

summary.Mean_RMSE_unjammed_deg = splitapply(@mean,results.RMSE_tracking_unjammed_deg,G);

summary.Mean_RMSE_jammed_deg = splitapply(@mean,results.RMSE_tracking_deg,G);

summary.Mean_est_RMSE_in_jam_deg = splitapply(@mean,results.RMSE_estimation_jam_deg,G);

summary.Max_angle_deg = splitapply(@max,results.Max_angle_deg,G);

summary.Max_control = splitapply(@max,results.Max_control,G);

summary.Constraint_failures = splitapply(@sum, ...
    results.Status ~= "No failure observed",G);

summary.Median_T_constraint_s = splitapply(@median,results.Holdover_time_s,G);

summary.Median_max_drift_deg = splitapply(@median,results.Max_drift_deg,G);

for i = 1:numel(delta_deg)

    name = sprintf('Median_T_%gdeg_s', delta_deg(i));

    summary.(name) = splitapply(@median,results.T_drift_s(:,i),G);

    name = sprintf('Censored_%gdeg_pct', delta_deg(i));

    summary.(name) = 100*splitapply(@mean,results.T_drift_censored(:,i),G);

end


%% Display

disp('========== MODEL-BASED HOLDOVER (predictor) vs BASELINE (hold last measurement) ==========');
fprintf('Jam from %g s to the end (%d seeds). Constraint holdover: time to an angle/input limit or solver failure. Drift: |theta_jammed - theta_unjammed| > delta.\n', ...
    jam_start, numel(seeds));
disp(summary);


%% Plot: drift from the twin, first seed

results_dir = fullfile(root,'09_Holdover_and_baseline','results');

if ~isfolder(results_dir)

    mkdir(results_dir);

end

fig = figure('Name','Drift from unjammed twin','Color','w');

try

    theme(fig,'light');

catch

end

tl = tiledlayout(fig,length(models),1,'TileSpacing','compact');

colours = [0 0.447 0.741; 0.85 0.325 0.098];   % MPC, LQG

styles = {'-','--'};                            % predictor, hold

for m = 1:length(models)

    ax = nexttile(tl);

    hold(ax,'on');

    for c = 1:length(controllers)

        for e = 1:length(estimators)

            sim = sims_first_seed{m,c,e};

            plot(ax, sim.t, rad2deg(drift_first_seed{m,c,e}), ...
                'Color',colours(c,:), 'LineStyle',styles{e}, 'LineWidth',1, ...
                'DisplayName',sprintf('%s, %s',controllers{c},estimators(e)));

        end

    end

    xline(ax, jam_start, ':k', 'HandleVisibility','off');

    ylabel(ax,'Drift [deg]');

    title(ax,sprintf('%s, seed %d',models{m},seeds(1)));

    grid(ax,'on');

    if m == 1

        legend(ax,'Location','northwest');

    end

end

xlabel(tl,'Time [s]');

try

    exportgraphics(fig,fullfile(results_dir,'baseline_drift.png'),'Resolution',200);

catch err

    warning('run_baseline_comparison:plot','Figure not saved: %s', err.message);

end


%% Save

filename = fullfile(results_dir,'baseline_comparison');

writetable(results,[filename '_runs.csv']);

save([filename '.mat'], ...
    'results','summary','delta_deg', ...
    'sims_first_seed','drift_first_seed', ...
    'models','controllers','estimators','seeds','jam_start');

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
