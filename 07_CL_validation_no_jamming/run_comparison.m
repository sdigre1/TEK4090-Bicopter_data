%% Initialization

clear;
clc;
close all;


%% Paths: step folders (Kalman filter, MPC, LQG, holdover time)

addpath(repo_root());   % any current folder works (see repo_root at the end)

root = setup_paths();


%% Select identified models

models = {'ARX1','ARX2','ARX3'};


%% Select controllers

controllers = {'MPC','LQG'};


%% Experimental settings

run_jamming = false;

jam_start = 5;

seeds = 301:330;


%% Initialize results

results = table();

simulations = cell(length(models), ...
                   length(controllers), ...
                   length(seeds));


%% Run experiments

for m = 1:length(models)

    for c = 1:length(controllers)

        for s = 1:length(seeds)


            %% Select experimental configuration

            model_name = models{m};

            controller_type = controllers{c};

            Seed = seeds(s);


            %% Enable or disable jamming

            if run_jamming

                actual_jam_start = jam_start;

            else

                actual_jam_start = Inf;

            end


            %% Display current experiment

            fprintf('\nRunning %s with %s, seed %d\n', ...
                controller_type,model_name,Seed);


            %% Run closed-loop simulation

            sim = simulate_closed_loop( ...
                model_name, ...
                controller_type, ...
                actual_jam_start, ...
                Seed);


            %% Calculate holdover time

            [holdover_time,status] = ...
                calculate_holdover_time(sim);


            %% Calculate performance metrics

            RMSE_tracking = rad2deg( ...
                sqrt(mean(sim.tracking_error.^2)));

            RMSE_estimation = rad2deg( ...
                sqrt(mean(sim.estimation_error.^2)));

            Max_angle = rad2deg( ...
                max(abs(sim.y_true)));

            RMS_control = sqrt(mean(sim.u.^2));

            Max_control = max(abs(sim.u));

            Angle_violations = sum(sim.angle_violation);

            Input_violations = sum(sim.input_violation);

            Numerical_failure = any(sim.numerical_failure);

            Solver_failures = sum(sim.solver_failure);


            %% Count samples at actuator limits

            Saturation_samples = sum( ...
                sim.u >= sim.u_max - 1e-6 | ...
                sim.u <= sim.u_min + 1e-6);
            
            %% Determine constraint satisfaction

            constraints_satisfied = ...
                Angle_violations == 0 && ...
                Input_violations == 0 && ...
                ~Numerical_failure;


            %% Store results in table

            row = table( ...
                string(model_name), ...
                string(controller_type), ...
                Seed, ...
                run_jamming, ...
                RMSE_tracking, ...
                RMSE_estimation, ...
                Max_angle, ...
                RMS_control, ...
                Max_control, ...
                Angle_violations, ...
                Input_violations, ...
                Saturation_samples, ...
                Numerical_failure, ...
                Solver_failures, ...
                constraints_satisfied, ...
                holdover_time, ...
                status, ...
                'VariableNames',{ ...
                'Model', ...
                'Controller', ...
                'Seed', ...
                'Jamming', ...
                'RMSE_tracking_deg', ...
                'RMSE_estimation_deg', ...
                'Max_angle_deg', ...
                'RMS_control', ...
                'Max_control', ...
                'Angle_violations', ...
                'Input_violations', ...
                'Saturation_samples', ...
                'Numerical_failure', ...
                'Solver_failures', ...
                'Constraints_satisfied', ...
                'Holdover_time_s', ...
                'Status'});


            if isempty(results)

                results = row;

            else

                results = [results; row];

            end


            %% Save simulation

            simulations{m,c,s} = sim;

        end

    end

end


%% Display numerical results

%% Group results by model and controller

[G,Model,Controller] = findgroups(results.Model, ...
    results.Controller);

%% Performance summary

performance_summary = table(Model,Controller);

performance_summary.Mean_tracking_RMSE = ...
    splitapply(@mean,results.RMSE_tracking_deg,G);

performance_summary.Max_tracking_RMSE = ...
    splitapply(@max,results.RMSE_tracking_deg,G);

performance_summary.Mean_estimation_RMSE = ...
    splitapply(@mean,results.RMSE_estimation_deg,G);

performance_summary.Max_estimation_RMSE = ...
    splitapply(@max,results.RMSE_estimation_deg,G);

performance_summary.Mean_RMS_control = ...
    splitapply(@mean,results.RMS_control,G);

performance_summary.Max_angle_deg = ...
    splitapply(@max,results.Max_angle_deg,G);

performance_summary.Max_control = ...
    splitapply(@max,results.Max_control,G);

%% Constraint summary

constraint_summary = table(Model,Controller);

constraint_summary.Number_of_runs = ...
    splitapply(@numel,results.Seed,G);

constraint_summary.Saturation_samples = ...
    splitapply(@sum,results.Saturation_samples,G);

constraint_summary.Angle_violations = ...
    splitapply(@sum,results.Angle_violations,G);

constraint_summary.Input_violations = ...
    splitapply(@sum,results.Input_violations,G);

constraint_summary.Numerical_failures = ...
    splitapply(@sum,results.Numerical_failure,G);

constraint_summary.Solver_failures = ...
    splitapply(@sum,results.Solver_failures,G);

successful_runs = results.Constraints_satisfied & ...
    results.Solver_failures == 0;

constraint_summary.Success_rate_percent = ...
    100*splitapply(@mean,successful_runs,G);

%% Display summarized results

disp('========== PERFORMANCE SUMMARY ==========');
disp(performance_summary);

disp('========== CONSTRAINT SUMMARY ==========');
disp(constraint_summary);


%% Plot comparisons

for m = 1:length(models)


    % Select simulations from first random seed

    sim_mpc = simulations{m,1,1};

    sim_lqg = simulations{m,2,1};


    figure('Name',models{m});


    %% Plot 1: Reference tracking

    subplot(3,1,1);

    plot(sim_mpc.t,rad2deg(sim_mpc.r), ...
        'k--','LineWidth',1.5);

    hold on;

    plot(sim_mpc.t,rad2deg(sim_mpc.y_true), ...
        'b','LineWidth',1.5);

    plot(sim_lqg.t,rad2deg(sim_lqg.y_true), ...
        'r','LineWidth',1.5);

    yline(rad2deg(sim_mpc.theta_max),'k:');

    yline(-rad2deg(sim_mpc.theta_max),'k:');

    if run_jamming

        xline(jam_start,'m--','Jamming');

    end

    xlabel('Time [s]');

    ylabel('Angle [deg]');

    title(['Reference tracking - ' models{m}]);

    legend('Reference','MPC','LQG');

    grid on;


    %% Plot 2: Estimation error

    subplot(3,1,2);

    plot(sim_mpc.t, ...
        rad2deg(sim_mpc.estimation_error), ...
        'b','LineWidth',1.5);

    hold on;

    plot(sim_lqg.t, ...
        rad2deg(sim_lqg.estimation_error), ...
        'r','LineWidth',1.5);

    if run_jamming

        xline(jam_start,'m--','Jamming');

    end

    xlabel('Time [s]');

    ylabel('Estimation error [deg]');

    title('Estimation error');

    legend('MPC','LQG');

    grid on;


    %% Plot 3: Control input

    subplot(3,1,3);

    plot(sim_mpc.t,sim_mpc.u, ...
        'b','LineWidth',1.5);

    hold on;

    plot(sim_lqg.t,sim_lqg.u, ...
        'r','LineWidth',1.5);

    yline(sim_mpc.u_max,'k:');

    yline(sim_mpc.u_min,'k:');

    if run_jamming

        xline(jam_start,'m--','Jamming');

    end

    xlabel('Time [s]');

    ylabel('Control input');

    title('Control effort');

    legend('MPC','LQG');

    grid on;

end


%% Create results directory

if run_jamming

    results_dir = fullfile(root,'10_Holdover_time_uncertainty','results');

else

    results_dir = fullfile(root,'07_CL_validation_no_jamming','results');

end

if ~isfolder(results_dir)

    mkdir(results_dir);

end


%% Save numerical results and simulation data

if run_jamming

    filename = fullfile(results_dir,'jamming_comparison');

else

    filename = fullfile(results_dir,'nominal_comparison');

end

% The full simulations of every run are ~100 MB, over GitHub's 100 MB file
% limit. The committed file keeps the tables and the first seed's runs (for
% the plots); all runs go to <name>_full.mat, which .gitignore leaves out.
writetable(results,[filename '_runs.csv']);
simulations_first_seed = simulations(:,:,1);

save([filename '.mat'], ...
    'results','performance_summary','constraint_summary', ...
    'simulations_first_seed', ...
    'models','controllers','seeds', ...
    'run_jamming','jam_start');

save_full = true;   % false skips the big file
if save_full
    save([filename '_full.mat'], 'simulations', 'models','controllers','seeds', '-v7.3');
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
