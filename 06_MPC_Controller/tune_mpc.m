function tune_mpc
% Automated nominal MPC tuning using the existing external Kalman filter.
% Lives in 06_MPC_Controller/; Kalman_Filter_Predictor.m comes from 04_Kalman_Filter/.
clc;
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(root); setup_paths();          % step folders, incl. 04_Kalman_Filter
addpath(here,'-begin');
assert(isfile(fullfile(here,'create_mpc.m')), 'Missing create_mpc.m in 06_MPC_Controller.');
assert(exist('Kalman_Filter_Predictor','file')==2, 'Missing Kalman_Filter_Predictor.m (04_Kalman_Filter).');
assert(exist('mpcmove','file')~=0 || ~isempty(which('mpc')), 'MPC Toolbox is required.');
oldVerbosity = mpcverbosity('off');
verbosityCleanup = onCleanup(@() mpcverbosity(oldVerbosity)); %#ok<NASGU>
oldRng = rng;
rngCleanup = onCleanup(@() rng(oldRng)); %#ok<NASGU>

%% 1. Configuration -- keep environment equal to the LQR experiment
names = ["ARX1"; "ARX2"; "ARX3"];
outputWeight = 5;
rateWeights = [0.01 0.03 0.1 0.3 1 3 10];   % input-rate weight grid (output weight 5)
mvWeight = 0;
Np = 50; Nc = 10;
% Noise measured on the rig (step 3, noise_settings.m), as in tune_lqr: the plant
% gets an input disturbance d ~ N(0,sigma_d^2), x(k+1) = A x + B (u + d), and
% sensor noise v ~ N(0,R_v). Each model's Kalman filter uses the measured noise,
% Q = sigma_d^2*B*B' with its own B and R = R_v (decided 19 Dec).
NS = noise_settings(); sigma_d = NS.sigma_d; R_v = NS.R_v;
Tsim = 20; amplitude = deg2rad(6); frequency = NaN;   % reference: seeded random steps within +-6 deg, new path per seed (07_CL_validation_no_jamming/reference_path.m)
uMax = 15; thetaMax = 0.3;   % input limit = identified range (+-15 PWM, 19 Dec runs), as in tune_lqr
trainSeeds = 1:10;
valSeeds = 201:230; % Same independent seeds as final LQR validation
exportAllTraces = false; % true also writes every sweep trace (~100 MB); validation traces are always written
boundTol = 1e-6; slackTol = 1e-8;
assert(isempty(intersect(trainSeeds,valSeeds)), 'Training and validation seeds overlap.');
assert(all(isfinite(rateWeights) & rateWeights>0) && numel(unique(rateWeights))==numel(rateWeights), 'Invalid rate weight grid.');

%% 2. Load and validate models
modelDir = fullfile(root,'01_ARX_identification');
M = cell(3,1);
for m = 1:3
    filename = fullfile(modelDir,char(names(m)+".mat"));
    assert(isfile(filename),'Missing model: %s',filename);
    s = load(filename);
    assert(all(isfield(s,{'A','B','C','D','Ts'})), 'Model must contain A,B,C,D,Ts.');
    n = size(s.A,1);
    assert(n>0 && isequal(size(s.A),[n n]) && isequal(size(s.B),[n 1]) && ...
        isequal(size(s.C),[1 n]) && isscalar(s.D) && s.D==0, ...
        'Expected SISO state-space model with D=0: %s',filename);
    assert(isreal(s.A) && isreal(s.B) && isreal(s.C) && all(isfinite([s.A(:);s.B(:);s.C(:)])), 'Invalid model matrices.');
    assert(isscalar(s.Ts) && isfinite(s.Ts) && s.Ts>0,'Invalid sample time.');
    M{m} = s;
end
p = M{1}; Ts = p.Ts; np = size(p.A,1);
assert(all(cellfun(@(s) abs(s.Ts-Ts)<1e-9,M)), 'All models must have the same sample time.');
t = (0:floor(Tsim/Ts+1e-9))'*Ts; N = numel(t);
assert(N>=2,'Simulation contains too few samples.');
ref = reference_path(t,trainSeeds(1));   % per-seed path, set again for every seed in runSweep
zeroOutputRMSE = rad2deg(sqrt(mean(ref.^2)));

%% 3. Results directory and reproducibility files
out = fullfile(here,'results','MPC',['run_' char(datetime('now','Format','yyMMdd_HHmmss'))]);   % short path (Windows 260-char limit); run_* is in .gitignore
mkdir(out); mkdir(fullfile(out,'models'));
for m = 1:3
    f = char(names(m)+".mat");
    copyfile(fullfile(modelDir,f),fullfile(out,'models',f));
end
copyfile([mfilename('fullpath') '.m'],out);
copyfile(fullfile(here,'create_mpc.m'),out);
copyfile(which('Kalman_Filter_Predictor'),out);
settings = table(Ts,Tsim,amplitude,frequency,uMax,thetaMax,Np,Nc, ...
    outputWeight,mvWeight,sigma_d,R_v,boundTol,slackTol,zeroOutputRMSE);
writetable(settings,fullfile(out,'experiment_settings.csv'));
writetable(table([repmat("Tuning",numel(trainSeeds),1);repmat("Validation",numel(valSeeds),1)], ...
    [trainSeeds(:);valSeeds(:)],'VariableNames',{'Stage','Seed'}),fullfile(out,'seeds.csv'));
report = fopen(fullfile(out,'MPC_Tuning_Report.md'),'w');
assert(report>=0,'Cannot create report.');
reportCleanup = onCleanup(@() fclose(report)); %#ok<NASGU>
fprintf(report,'# MPC tuning report\n\n');
fprintf(report,'ARX1 is the common simulated plant; ARX1, ARX2 and ARX3 are the internal controller/estimator models. Nominal measurements only (no jamming).\n\n');
fprintf(report,'Ts = %.9g s; Tsim = %.9g s; reference: seeded random steps within +/-%.6g deg (reference_path.m); limits +/-%.6g input and +/-%.6g rad angle. Np = %d, Nc = %d.\n\n',Ts,Tsim,rad2deg(amplitude),uMax,thetaMax,Np,Nc);
fprintf(report,'Rig noise (step 3): input disturbance sigma_d = %.4g PWM, sensor R_v = %.4g rad^2; each model''s Kalman filter uses Q = sigma_d^2*B*B'' (own B) and R = R_v. Output weight = %.6g; input magnitude weight = %.6g. Input rate grid = %s.\n\n',sigma_d,R_v,outputWeight,mvWeight,mat2str(rateWeights));
fprintf(report,'MPC uses the external Kalman filter and current scalar reference (no future reference preview). Input limits are hard, predicted output limits are soft (ECR = 1), input/output scales are 1, slack penalty is 1e5. True angle violations are measured independently. A positive QP iteration count is required; nonpositive counts are conservatively treated as solver failures.\n\n');
fprintf(report,'All candidates receive identical exogenous noise for each seed, with trajectories differing because controls differ. A feasible weight has no failed runs, solver failures, true angle/input violations or slack activations above tolerance. Prefer zero input-bound contacts among feasible weights if available; then minimize mean tracking RMSE, using RMS control and RMS input increment as tie breakers. Bound contacts do not themselves violate a hard input constraint.\n\n');
fprintf(report,'Training seeds: %s. Independent validation seeds: %s. Zero-output reference-only benchmark = %.6g deg RMSE (not an uncontrolled noisy simulation).\n\n',mat2str(trainSeeds),mat2str(valSeeds),zeroOutputRMSE);

%% 4. Sweep and select a common weight
train = runSweep(rateWeights,trainSeeds,'sweep_timeseries.csv',exportAllTraces);
writetable(train,fullfile(out,'all_trials.csv'));
summary = summarize(train,rateWeights);
summary.Feasible = summary.Failures==0 & summary.SolverFailures==0 & ...
    summary.AngleViolations==0 & summary.InputViolations==0 & summary.SlackSamples==0;
summary.NoBoundContacts = summary.Feasible & summary.InputBoundSamples==0;
writetable(summary,fullfile(out,'common_weight_summary.csv'));
perModel = table();
for m = 1:3
    a = summarize(train(train.Model==names(m),:),rateWeights);
    a.Model = repmat(names(m),height(a),1);
    perModel = [perModel;a]; %#ok<AGROW>
end
writetable(perModel,fullfile(out,'per_model_summary.csv'));
if ~any(summary.Feasible)
    fprintf(report,'## Selection\n\nNo common feasible weight found. Inspect all_trials.csv and common_weight_summary.csv. Do not finalize.\n');
    warning('No feasible weight. Results saved in %s',out);
    return;
end
rankedAll = sortrows(summary(summary.Feasible,:),{'MeanTrackingRMSE_deg','MeanRMSControl','MeanRMSDeltaU','RateWeight'});
writetable(rankedAll(1,:),fullfile(out,'best_feasible_tracking.csv'));
if any(summary.NoBoundContacts)
    pool = summary(summary.NoBoundContacts,:);
    selectionRule = 'zero nominal bound contacts preferred';
else
    pool = summary(summary.Feasible,:);
    selectionRule = 'no contact-free candidate found; selected best feasible tracking';
end
ranked = sortrows(pool,{'MeanTrackingRMSE_deg','MeanRMSControl','MeanRMSDeltaU','RateWeight'});
best = ranked(1,:);
writetable(best,fullfile(out,'selected_settings.csv'));
fprintf(report,'## Selected settings (provisional)\n\nOutput weight = %.9g; rate weight = %.9g; input magnitude weight = %.9g. Selection rule: %s. Mean tracking RMSE = %.6g deg; RMS control = %.6g; RMS input increment = %.6g; bound contacts = %g.\n\n',outputWeight,best.RateWeight,mvWeight,selectionRule,best.MeanTrackingRMSE_deg,best.MeanRMSControl,best.MeanRMSDeltaU,best.InputBoundSamples);
fprintf(report,'Best feasible tracking candidate irrespective of bound contacts: rate weight %.9g, mean RMSE %.6g deg, contacts %g.\n\n',rankedAll.RateWeight(1),rankedAll.MeanTrackingRMSE_deg(1),rankedAll.InputBoundSamples(1));

%% 5. Independent validation of the selected weight
val = runSweep(best.RateWeight,valSeeds,'validation_timeseries.csv',true);
writetable(val,fullfile(out,'validation_trials.csv'));
vs = table();
for m = 1:3
    a = summarize(val(val.Model==names(m),:),best.RateWeight);
    a.Model = names(m);
    vs = [vs;a]; %#ok<AGROW>
end
vs.Feasible = vs.Failures==0 & vs.SolverFailures==0 & vs.AngleViolations==0 & vs.InputViolations==0 & vs.SlackSamples==0;
vs.NoBoundContacts = vs.Feasible & vs.InputBoundSamples==0;
writetable(vs,fullfile(out,'validation_summary.csv'));
fprintf(report,'## Independent validation\n\n| Model | Mean tracking RMSE (deg) | Worst run (deg) | Mean RMS input | Mean RMS delta u | Bound contacts | Angle violations | Input violations | Solver failures | Slack samples | Failed runs |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n');
for m = 1:height(vs)
    fprintf(report,'| %s | %.6g | %.6g | %.6g | %.6g | %g | %g | %g | %g | %g | %g |\n',char(vs.Model(m)),vs.MeanTrackingRMSE_deg(m),vs.WorstRunRMSE_deg(m),vs.MeanRMSControl(m),vs.MeanRMSDeltaU(m),vs.InputBoundSamples(m),vs.AngleViolations(m),vs.InputViolations(m),vs.SolverFailures(m),vs.SlackSamples(m),vs.Failures(m));
end
if ~all(vs.Feasible)
    fprintf(report,'\n**Validation did not pass the feasibility checks. Do not finalize these weights.**\n');
elseif ~all(vs.NoBoundContacts)
    fprintf(report,'\nValidation passed feasibility checks but reached input bounds. Review the tracking/control trade-off before finalizing.\n');
else
    fprintf(report,'\nValidation passed feasibility checks with no input-bound contacts. Review tracking quality before finalizing.\n');
end
fprintf(report,'\n## Limitations\n\nARX1 as simulated plant favors the matching model. Noise levels are measured on the rig (step 3) but modelled as white. The input limit is the identification amplitude of the rig runs, not the actuator range. Fixed horizons, scales and weight grid restrict the search; output constraints are soft and cannot guarantee true angle safety under mismatch. Finite nominal simulations do not prove stability or holdover performance. A low tracking RMSE should be assessed against the reference amplitude and noise-free response.\n');
fprintf('\nSweep over the input-rate weight (training seeds, all three models):\n'); disp(summary(:,{'RateWeight','MeanTrackingRMSE_deg','MeanRMSControl','MaxInput','InputBoundSamples','AngleViolations','SlackSamples','Failures','SolverFailures'}));
fprintf('Selected (%s):\n',selectionRule); disp(best); disp(vs);
fprintf('Results saved in:\n%s\n',out);

%% Nested simulation functions
    function T = runSweep(weights,seeds,traceName,exportTrace)
        rows = cell(3*numel(weights)*numel(seeds),1);
        first = true; ii = 0;
        for j = 1:numel(weights)
            for modelIndex = 1:3
                s = M{modelIndex}; nx = size(s.A,1);
                designError = "";
                try
                    obj = create_mpc(s.A,s.B,s.C,s.D,s.Ts);
                    % Override these settings explicitly, without editing create_mpc.m.
                    obj.PredictionHorizon = Np;
                    obj.ControlHorizon = Nc;
                    obj.Weights.OutputVariables = outputWeight;
                    obj.Weights.ManipulatedVariables = mvWeight;
                    obj.Weights.ManipulatedVariablesRate = weights(j);
                    obj.Weights.ECR = 1e5;
                    obj.MV.Min = -uMax; obj.MV.Max = uMax;
                    obj.MV.MinECR = 0; obj.MV.MaxECR = 0;
                    obj.MV.RateMin = -Inf; obj.MV.RateMax = Inf;
                    obj.MV.ScaleFactor = 1;
                    obj.OV.Min = -thetaMax; obj.OV.Max = thetaMax;
                    obj.OV.MinECR = 1; obj.OV.MaxECR = 1;
                    obj.OV.ScaleFactor = 1;
                    setoutdist(obj,'model',tf(0));
                    setEstimator(obj,'custom');
                catch ME
                    designError = string(ME.message);
                end
                for seed = seeds
                    ref = reference_path(t,seed);
                    rng(seed,'twister');
                    d = NS.sigma_d*randn(N,1);   % same draws as tune_lqr for the same seed
                    v = sqrt(NS.R_v)*randn(N,1);
                    y = nan(N,1); ym = y; yh = y; u = y; iterations = y; slack = y;
                    status = designError;
                    if strlength(status)==0
                        try
                            xc = mpcstate(obj); % Fresh state and last move for every trial
                            x = zeros(np,1); xh = zeros(nx,1); P = eye(nx); Q = NS.Q_kf(s.B);
                            assert(numel(xc.Plant)==nx,'MPC plant state dimension differs from KF.');
                            for k = 1:N
                                if k>1, x = p.A*x+p.B*(u(k-1)+d(k-1)); end
                                y(k) = p.C*x; ym(k) = y(k)+v(k);
                                if k>1
                                    [xh,P,yh(k)] = Kalman_Filter_Predictor(s.A,s.B,s.C,s.D,Q,NS.R_kf,xh,P,u(k-1),0,ym(k),true);
                                else
                                    yh(k) = s.C*xh;
                                end
                                xc.Plant = xh;
                                if ~isempty(xc.Disturbance), xc.Disturbance = zeros(size(xc.Disturbance)); end
                                if ~isempty(xc.Noise), xc.Noise = zeros(size(xc.Noise)); end
                                [u(k),info] = mpcmove(obj,xc,[],ref(k));
                                iterations(k) = info.Iterations;
                                slack(k) = info.Slack;
                                if ~all(isfinite([x;xh;P(:);y(k);yh(k);u(k);iterations(k);slack(k)]))
                                    error('Nonfinite simulation at sample %d.',k);
                                end
                                % Do not clip the MPC command or hide solver failures.
                                % Continue using the returned command (often the previous move on failure).
                            end
                        catch ME
                            status = string(ME.message);
                        end
                    end
                    failed = strlength(status)>0;
                    solverFailures = sum(isfinite(iterations) & iterations<=0);
                    if failed
                        metrics = nan(1,11);
                    else
                        e = rad2deg(ref-y); ee = rad2deg(y-yh);
                        metrics = [sqrt(mean(e.^2)),max(abs(e)),sqrt(mean(ee.^2)), ...
                            sqrt(mean(u.^2)),sqrt(mean(diff(u).^2)),max(abs(u)), ...
                            sum(abs(abs(u)-uMax)<=boundTol),sum(abs(u)>uMax+boundTol), ...
                            sum(abs(y)>thetaMax),sum(slack>slackTol),max(slack)];
                    end
                    ii = ii+1;
                    rows{ii} = table(names(modelIndex),outputWeight,weights(j),seed,failed,status,solverFailures, ...
                        metrics(1),metrics(2),metrics(3),metrics(4),metrics(5),metrics(6),metrics(7),metrics(8),metrics(9),metrics(10),metrics(11), ...
                        'VariableNames',{'Model','OutputWeight','RateWeight','Seed','Failed','Status','SolverFailures', ...
                        'TrackingRMSE_deg','MaxTrackingError_deg','EstimationRMSE_deg','RMSControl','RMSDeltaU','MaxInput','InputBoundSamples','InputViolations','AngleViolations','SlackSamples','MaxSlack'});
                    if exportTrace
                        trace = table(repmat(names(modelIndex),N,1),repmat(outputWeight,N,1),repmat(weights(j),N,1),repmat(seed,N,1), ...
                            t,ref,y,ym,yh,u,ref-y,y-yh,iterations,slack, ...
                            'VariableNames',{'Model','OutputWeight','RateWeight','Seed','Time_s','Reference_rad','TrueAngle_rad','MeasuredAngle_rad','EstimatedAngle_rad','AppliedInput','TrackingError_rad','EstimationError_rad','SolverIterations','Slack'});
                        file = fullfile(out,traceName);
                        if first, writetable(trace,file); first = false;
                        else, writetable(trace,file,'WriteMode','append','WriteVariableNames',false); end
                    end
                end
            end
            fprintf('Completed rate weight %.6g (%d/%d)\n',weights(j),j,numel(weights));
        end
        T = vertcat(rows{:});
    end

    function T = summarize(raw,weights)
        rows = cell(numel(weights),1);
        for j = 1:numel(weights)
            a = raw(raw.RateWeight==weights(j),:);
            good = a(~a.Failed,:);
            if isempty(good)
                z = nan(1,12);
            else
                ms = unique(good.Model); mm = zeros(numel(ms),1);
                for k = 1:numel(ms), mm(k) = mean(good.TrackingRMSE_deg(good.Model==ms(k))); end
                z = [mean(good.TrackingRMSE_deg),max(mm),max(good.TrackingRMSE_deg),max(good.MaxTrackingError_deg), ...
                    mean(good.EstimationRMSE_deg),mean(good.RMSControl),mean(good.RMSDeltaU),max(good.MaxInput), ...
                    sum(good.InputBoundSamples),sum(good.InputViolations),sum(good.AngleViolations),sum(good.SlackSamples)];
            end
            rows{j} = table(outputWeight,weights(j),height(a),sum(a.Failed),sum(a.SolverFailures), ...
                z(1),z(2),z(3),z(4),z(5),z(6),z(7),z(8),z(9),z(10),z(11),z(12), ...
                'VariableNames',{'OutputWeight','RateWeight','Trials','Failures','SolverFailures','MeanTrackingRMSE_deg','WorstModelMeanRMSE_deg','WorstRunRMSE_deg','MaxTrackingError_deg','MeanEstimationRMSE_deg','MeanRMSControl','MeanRMSDeltaU','MaxInput','InputBoundSamples','InputViolations','AngleViolations','SlackSamples'});
        end
        T = vertcat(rows{:});
    end
end
