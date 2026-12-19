function refine_mpc_tuning
% Targeted nominal MPC sweep and noise-free / zero-input diagnostics.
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
rateWeights = [0.001 0.1 0.3 0.5 0.6 0.7 0.8 0.9 1 10];
mvWeight = 0;
Np = 50; Nc = 10;
% Noise measured on the rig (step 3, noise_settings.m), as in tune_lqr: the plant
% gets an input disturbance d ~ N(0,sigma_d^2), x(k+1) = A x + B (u + d), and
% sensor noise v ~ N(0,R_v). Each model's Kalman filter uses the measured noise,
% Q = sigma_d^2*B*B' with its own B and R = R_v (decided 19 Dec).
NS = noise_settings(); sigma_d = NS.sigma_d; R_v = NS.R_v;
Tsim = 20; amplitude = deg2rad(5); frequency = NaN;   % reference: seeded random steps within +-5 deg, new path per seed (07_CL_validation_no_jamming/reference_path.m)
uMax = 15; thetaMax = 0.3;   % input limit = identified range (+-15 PWM, 19 Dec runs), as in tune_lqr
trainSeeds = 1:10;
noiseFreeSeeds = 1; % Identical deterministic trajectory for every seed
exportAllTraces = false; % true also exports noisy time-series for all trials
boundTol = 1e-6; slackTol = 1e-8;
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
ref = reference_path(t,trainSeeds(1));   % per-seed path, set again for every seed below
zeroOutputRMSE = rad2deg(sqrt(mean(ref.^2)));

%% 3. Results and experiment settings
out = fullfile(here,'results','MPC_refine',['run_' char(datetime('now','Format','yyMMdd_HHmmss'))]);   % short path (Windows 260-char limit)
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
writetable(table(trainSeeds(:),'VariableNames',{'Seed'}),fullfile(out,'seeds.csv'));

%% 4. Same-noise zero-input baseline
% Same ARX1 plant, initial condition and disturbance realizations as MPC.
baselineRows = cell(numel(trainSeeds),1);
for j = 1:numel(trainSeeds)
    seed = trainSeeds(j);
    ref = reference_path(t,seed);
    rng(seed,'twister');
    d = NS.sigma_d*randn(N,1);
    v = sqrt(NS.R_v)*randn(N,1);
    x = zeros(np,1); y = nan(N,1);
    for k = 1:N
        if k>1, x = p.A*x+p.B*d(k-1); end
        y(k) = p.C*x;
        if ~all(isfinite([x;y(k)])), break; end
    end
    failed = any(~isfinite(y));
    e = rad2deg(ref-y);
    baselineRows{j} = table(seed,failed,sqrt(mean(e.^2)),max(abs(e)),sum(abs(y)>thetaMax), ...
        'VariableNames',{'Seed','Failed','TrackingRMSE_deg','MaxTrackingError_deg','AngleViolations'});
    trace = table(repmat(seed,N,1),t,ref,y,y+v,zeros(N,1),ref-y, ...
        'VariableNames',{'Seed','Time_s','Reference_rad','TrueAngle_rad','MeasuredAngle_rad','AppliedInput','TrackingError_rad'});
    file = fullfile(out,'zero_input_timeseries.csv');
    if j==1, writetable(trace,file);
    else, writetable(trace,file,'WriteMode','append','WriteVariableNames',false); end
end
baseline = vertcat(baselineRows{:});
writetable(baseline,fullfile(out,'zero_input_trials.csv'));

%% 5. Fine grid under the original noise and without simulated noise
% The KF tuning remains unchanged in both scenarios.
noisy = runSweep(rateWeights,trainSeeds,'noisy_timeseries.csv',exportAllTraces,true);
clean = runSweep(rateWeights,noiseFreeSeeds,'noise_free_timeseries.csv',true,false);
% Match every noisy trial to the baseline with the same random seed.
[matched,idx] = ismember(noisy.Seed,baseline.Seed);
assert(all(matched),'Missing zero-input baseline seed.');
noisy.BaselineRMSE_deg = baseline.TrackingRMSE_deg(idx);
noisy.BaselineRMSE_deg(baseline.Failed(idx)) = NaN;
noisy.ImprovementOverBaseline_deg = noisy.BaselineRMSE_deg-noisy.TrackingRMSE_deg;
writetable(noisy,fullfile(out,'all_trials.csv'));
writetable(clean,fullfile(out,'noise_free_trials.csv'));

summary = makeSummary(noisy);
cleanSummary = makeSummary(clean);
writetable(summary,fullfile(out,'common_weight_summary.csv'));
writetable(cleanSummary,fullfile(out,'noise_free_summary.csv'));
perModel = table(); cleanPerModel = table();
for m = 1:3
    a = makeSummary(noisy(noisy.Model==names(m),:));
    b = makeSummary(clean(clean.Model==names(m),:));
    a.Model = repmat(names(m),height(a),1);
    b.Model = repmat(names(m),height(b),1);
    perModel = [perModel;a]; %#ok<AGROW>
    cleanPerModel = [cleanPerModel;b]; %#ok<AGROW>
end
writetable(perModel,fullfile(out,'per_model_summary.csv'));
writetable(cleanPerModel,fullfile(out,'noise_free_per_model.csv'));

%% 6. Diagnostic report -- no final selection yet
report = fopen(fullfile(out,'MPC_Refinement_Report.md'),'w');
assert(report>=0,'Cannot create report.');
reportCleanup = onCleanup(@() fclose(report)); %#ok<NASGU>
fprintf(report,'# MPC refinement and tracking diagnostics\n\n');
fprintf(report,'Same ARX1 simulated plant and external KF as the original tuning. No jamming. Output weight %.6g; MV weight %.6g; Np %d; Nc %d. Rate weights %s.\n\n',outputWeight,mvWeight,Np,Nc,mat2str(rateWeights));
fprintf(report,'Noisy trials use the rig noise: input disturbance sigma_d = %.4g PWM and sensor R_v = %.4g rad^2; noise-free trials set the generated process and sensor noise to zero without changing the estimator tuning. The zero-input noisy baseline uses the same plant disturbance sequences, reference and initial state. Positive paired improvement means MPC reduces tracking RMSE relative to that baseline.\n\n',sigma_d,R_v);
fprintf(report,'Tuning seeds %s. These are reused tuning seeds, not independent validation. Input constraints +/-%.6g; true angle threshold +/-%.6g rad. No changes to the horizons or the controller implementation are made.\n\n',mat2str(trainSeeds),uMax,thetaMax);
fprintf(report,'Zero-output reference-only RMSE: %.6g deg. Noisy zero-input mean RMSE (finite successful runs only): %.6g deg; failed baseline trials: %d.\n\n',zeroOutputRMSE,mean(baseline.TrackingRMSE_deg(~baseline.Failed)),sum(baseline.Failed));
fprintf(report,'| Rate weight | Noisy mean RMSE (deg) | Paired improvement (deg) | Noise-free mean RMSE (deg) | RMS input | Peak input | Bound contacts | Noisy feasible | Noise-free feasible |\n');
fprintf(report,'|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n');
for j = 1:height(summary)
    fprintf(report,'| %.6g | %.6g | %.6g | %.6g | %.6g | %.6g | %g | %d | %d |\n', ...
        summary.RateWeight(j),summary.MeanTrackingRMSE_deg(j),summary.MeanImprovementOverBaseline_deg(j), ...
        cleanSummary.MeanTrackingRMSE_deg(j),summary.MeanRMSControl(j),summary.MaxInput(j), ...
        summary.InputBoundSamples(j),summary.Feasible(j),cleanSummary.Feasible(j));
end
fprintf(report,'\nNo final settings are selected automatically. Assess tracking in the noise-free and noisy scenarios, input headroom, constraint satisfaction and performance relative to zero input before choosing a candidate for independent validation. A hard-bound contact is not itself a constraint violation. ARX1 is a proxy plant and favors the matching model; assumed noise may not match hardware. Finite simulations do not establish stability or holdover.\n');
disp(summary); disp(cleanSummary);
fprintf('Results saved in:\n%s\n',out);

    function T = makeSummary(raw)
        T = summarize(raw,rateWeights);
        T.Feasible = T.Failures==0 & T.SolverFailures==0 & ...
            T.AngleViolations==0 & T.InputViolations==0 & T.SlackSamples==0;
        T.NoBoundContacts = T.Feasible & T.InputBoundSamples==0;
        if ismember('ImprovementOverBaseline_deg',raw.Properties.VariableNames)
            imp = nan(height(T),1);
            for j = 1:height(T)
                a = raw(raw.RateWeight==T.RateWeight(j) & ~raw.Failed,:);
                z = a.ImprovementOverBaseline_deg;
                if ~isempty(z) && all(isfinite(z)), imp(j) = mean(z); end
            end
            T.MeanImprovementOverBaseline_deg = imp;
        end
    end

%% Nested simulation functions
    function T = runSweep(weights,seeds,traceName,exportTrace,withNoise)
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
                    if ~withNoise, d(:)=0; v(:)=0; end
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
