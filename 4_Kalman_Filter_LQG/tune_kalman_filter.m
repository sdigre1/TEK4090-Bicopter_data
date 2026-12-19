function tune_kalman_filter
% Lives in 4_Kalman_Filter_LQG/. Uses Kalman_Filter_Predictor.m in the same folder.
% Nominal (no jamming) open-loop tuning on a common simulated plant.

clc;

%% 1. Paths and settings
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
modelDir = fullfile(root,'1_ARX_identification');
modelNames = ["ARX1","ARX2","ARX3"];
referenceName = "ARX1"; % Change only if a different reference is justified.
assert(isfile(fullfile(here,'Kalman_Filter_Predictor.m')), ...
    'Kalman_Filter_Predictor.m must be in 4_Kalman_Filter_LQG.');
addpath(fullfile(root,'3_Parameter_estimation'));
addpath(here,'-begin');

% Noise measured on the rig in step 3 (noise_settings.m). The simulated plant
% gets an input disturbance d ~ N(0,sigma_d^2), x(k+1) = A x + B (u + d), and
% sensor noise v ~ N(0,R_v). The filter of each model uses
% Q = q * sigma_d^2*B*B' (the model's own B) and R = r * R_v, so the grids
% below are SCALES: q = r = 1 is the filter that knows the true noise.
NS = noise_settings();
qValues = [0.1 0.3 1 3 10];         % Q_filter = q * NS.Q_kf(B)
rValues = [0.3 1 3];                % R_filter = r * NS.R_kf
Tsim = 15;                         % seconds
inputFrequency = 0.2;              % Hz, as the closed-loop reference
inputAmplitude = NaN;              % set below from ARX1: moves it about +-2 deg
angleLimit = 0.3;                   % rad; nominal operating envelope
trainSeeds = 1:10;
validationSeeds = 101:110;
exportAllTraces = true;             % false: retain all trial metrics, not all traces

%% 2. Load and check all identified models
M = numel(modelNames);
models = cell(M,1);
nx = zeros(M,1); sampleTime = nx; feedthrough = nx; spectralRadius = nx;
for m = 1:M
    file = fullfile(modelDir,char(modelNames(m) + ".mat"));
    models{m} = readModel(file);
    S = models{m};
    nx(m) = size(S.A,1);
    sampleTime(m) = S.Ts;
    feedthrough(m) = S.D;
    spectralRadius(m) = max(abs(eig(S.A)));
end
pIndex = find(modelNames == referenceName,1);
assert(~isempty(pIndex),'Unknown reference plant.');
plant = models{pIndex};
Ts = plant.Ts;
dcPlant = plant.C*((eye(size(plant.A,1))-plant.A)\plant.B);   % rad per PWM
inputAmplitude = deg2rad(2)/abs(dcPlant);                    % PWM
assert(all(abs(sampleTime-Ts) < 1e-9), ...
    'Sample times differ. Identify/convert models at a common Ts before comparing.');
if any(feedthrough ~= 0)
    warning(['Nonzero D detected. This open-loop estimator supports known D*u, ' ...
        'but your existing closed-loop MPC/LQG simulation assumes D=0. ' ...
        'Resolve that mismatch before using those scripts; do not simply zero D.']);
end
if spectralRadius(pIndex) >= 1
    warning('Reference plant is not strictly Schur stable. Checking simulated operating envelope.');
end
metadata = table(modelNames(:),nx,sampleTime,feedthrough,spectralRadius, ...
    'VariableNames',{'Model','StateDimension','Ts_s','D','SpectralRadius'});
disp(metadata);

t = (0:floor(Tsim/Ts+1e-9))'*Ts;
assert(numel(t)>=2,'Simulation needs at least two samples.');
u = inputAmplitude*sin(2*pi*inputFrequency*t);

%% 3. Generate fixed plant/sensor realizations, independent of filter Q/R
% Each realization is reused by ALL filter candidates and ALL models.
trainData = makeData(plant,t,u,NS,trainSeeds,angleLimit);
valData = makeData(plant,t,u,NS,validationSeeds,angleLimit);

%% 4. New results folder; preserve exact models used
% Short folder names on purpose: the repo sits deep in OneDrive, and Windows
% (and git) fail on paths longer than 260 characters. run_* is in .gitignore.
outDir = fullfile(here,'results','KF', ...
    ['run_' char(datetime('now','Format','yyMMdd_HHmmss'))]);
assert(~isfolder(outDir),'Results folder already exists. Run again.');
mkdir(outDir);
mkdir(fullfile(outDir,'models'));
for m = 1:M
    name = char(modelNames(m) + ".mat");
    copyfile(fullfile(modelDir,name),fullfile(outDir,'models',name));
end
copyfile([mfilename('fullpath') '.m'],fullfile(outDir,'tune_kalman_filter.m'));
copyfile(fullfile(here,'Kalman_Filter_Predictor.m'),outDir);
writetable(metadata,fullfile(outDir,'model_metadata.csv'));

%% 5. Sweep all Q/R combinations
[QQ,RR] = ndgrid(qValues,rValues);
pairs = [QQ(:),RR(:)];
J = size(pairs,1);
S = numel(trainSeeds);
metrics = nan(M,J,S,4); % RMSE, max error, sensor RMSE, 2-sigma coverage
raw = nan(M*J*S,8);
row = 0;
for m = 1:M
    for j = 1:J
        q = pairs(j,1); r = pairs(j,2);
        for s = 1:S
            [yhat,sigma,v] = estimate(models{m},trainData{s},u,q,r,NS);
            metrics(m,j,s,:) = reshape(v,1,1,1,4);
            row = row+1;
            raw(row,:) = [m,q,r,trainSeeds(s),v];
            if exportAllTraces
                appendTrace(fullfile(outDir,'sweep_timeseries.csv'), ...
                    modelNames(m),q,r,trainSeeds(s),t,u,trainData{s},yhat,sigma);
            end
        end
    end
    fprintf('Finished %s (%d/%d models).\n',char(modelNames(m)),m,M);
end
trials = trialTable(raw,modelNames);
writetable(trials,fullfile(outDir,'all_trials.csv'));

%% 6. Summarize each candidate and select one common Q/R policy
avgRMSE = reshape(mean(metrics(:,:,:,1),3),M,J);
worstRMSE = reshape(max(metrics(:,:,:,1),[],3),M,J);
maxError = reshape(max(metrics(:,:,:,2),[],3),M,J);
coverage = reshape(mean(metrics(:,:,:,4),3),M,J);
summary = table(repelem(modelNames(:),J),repmat(pairs(:,1),M,1), ...
    repmat(pairs(:,2),M,1),reshape(avgRMSE.',[],1), ...
    reshape(worstRMSE.',[],1),reshape(maxError.',[],1), ...
    reshape(coverage.',[],1), 'VariableNames', ...
    {'Model','q','R','MeanRMSE_deg','WorstRunRMSE_deg','MaxError_deg','MeanCoverage2Sigma_pct'});
writetable(summary,fullfile(outDir,'sweep_summary.csv'));

% Equal weight per model; smallest mean nominal RMSE wins.
% Tie-break: prefer r closer to 1 (the measured sensor noise), then smaller q.
score = mean(avgRMSE,1).';
common = table(pairs(:,1),pairs(:,2),score,max(avgRMSE,[],1).', ...
    abs(log10(pairs(:,2))), 'VariableNames', ...
    {'q','R','MeanRMSE_deg','WorstModelMeanRMSE_deg','RDistance'});
common = sortrows(common,{'MeanRMSE_deg','RDistance','q'});
writetable(common,fullfile(outDir,'common_pair_summary.csv'));
assert(isfinite(common.MeanRMSE_deg(1)),'No finite common tuning candidate.');
qBest = common.q(1); RBest = common.R(1);
selected = common(1,{'q','R','MeanRMSE_deg','WorstModelMeanRMSE_deg'});
writetable(selected,fullfile(outDir,'selected_settings.csv'));

% Also record each model's own optimum as a diagnostic (not the default).
individual = summary([],:);
for m = 1:M
    ix = find(summary.Model == modelNames(m));
    ranking = [summary.MeanRMSE_deg(ix),abs(log10(summary.R(ix))),summary.q(ix)];
    [~,order] = sortrows(ranking,[1 2 3]);
    individual = [individual; summary(ix(order(1)),:)]; %#ok<AGROW>
end
writetable(individual,fullfile(outDir,'best_per_model.csv'));

%% 7. Independent validation of the selected common pair (no re-tuning)
V = numel(validationSeeds);
valRaw = nan(M*V,8);
row = 0;
for m = 1:M
    for s = 1:V
        [yhat,sigma,v] = estimate(models{m},valData{s},u,qBest,RBest,NS);
        row = row+1;
        valRaw(row,:) = [m,qBest,RBest,validationSeeds(s),v];
        appendTrace(fullfile(outDir,'validation_timeseries.csv'), ...
            modelNames(m),qBest,RBest,validationSeeds(s),t,u,valData{s},yhat,sigma);
    end
end
validation = trialTable(valRaw,modelNames);
writetable(validation,fullfile(outDir,'validation_trials.csv'));
valMean = zeros(M,1); valWorst = valMean; valMax = valMean; valSensor = valMean;
for m = 1:M
    ix = validation.Model == modelNames(m);
    valMean(m) = mean(validation.RMSE_deg(ix));
    valWorst(m) = max(validation.RMSE_deg(ix));
    valMax(m) = max(validation.MaxError_deg(ix));
    valSensor(m) = mean(validation.SensorRMSE_deg(ix));
end
validationSummary = table(modelNames(:),valMean,valWorst,valMax,valSensor, ...
    'VariableNames',{'Model','MeanRMSE_deg','WorstRunRMSE_deg','MaxError_deg','MeanSensorRMSE_deg'});
writetable(validationSummary,fullfile(outDir,'validation_summary.csv'));

%% 8. Write an explanation with actual results
fid = fopen(fullfile(outDir,'Kalman_Tuning_Report.md'),'w');
assert(fid ~= -1,'Could not create Markdown report.');
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'# Kalman filter tuning results\n\n');
fprintf(fid,'## Method\n\n');
fprintf(fid,['Common simulated reference plant: **%s**. No jamming; known input. ' ...
    'Each of the three identified models is used by the existing Kalman filter. ' ...
    'All candidates receive identical true and measured signals for a given seed.\n\n'],char(referenceName));
fprintf(fid,'- Ts: %.9g s; duration: %.6g s; input: %.6g sin(2*pi*%.6g*t).\n',Ts,t(end),inputAmplitude,inputFrequency);
fprintf(fid,'- Plant noise measured on the rig (step 3, noise_settings.m): input disturbance sigma_d = %.4g PWM; sensor variance R_v = %.4g rad^2.\n',NS.sigma_d,NS.R_v);
fprintf(fid,'- Q_filter = q * sigma_d^2*B*B'' with each model''s own B; R_filter = r * R_v. P0 = I. q = r = 1 is the filter that knows the true noise.\n');
fprintf(fid,'- q grid: `%s`; R grid: `%s`.\n',mat2str(qValues),mat2str(rValues));
fprintf(fid,'- Tuning seeds: `%s`; independent validation seeds: `%s`.\n',mat2str(trainSeeds),mat2str(validationSeeds));
fprintf(fid,'- %d candidates x %d models x %d tuning seeds = %d trials.\n',J,M,S,M*J*S);
fprintf(fid,['- RMSE and maximum error compare the estimated angle against the simulated true angle, in degrees. ' ...
    'The known initial sample is excluded. Coverage is the percentage of samples within two predicted output standard deviations.\n\n']);
fprintf(fid,'## Selected common setting\n\n');
fprintf(fid,'- q = **%.8g**; r = **%.8g** (scales on sigma_d^2*B*B'' and R_v).\n',qBest,RBest);
fprintf(fid,'- Mean tuning RMSE across models and seeds: %.8g deg.\n',selected.MeanRMSE_deg);
fprintf(fid,'- Worst model mean tuning RMSE: %.8g deg.\n\n',selected.WorstModelMeanRMSE_deg);
fprintf(fid,['Selection minimizes the equally weighted mean of nominal angle RMSE across models and seeds. ' ...
    'Exact ties favor r nearest 1, then smaller q. The same scalar tuning policy is selected for MPC and LQG.\n\n']);
if any(qBest == qValues([1 end])) || any(RBest == rValues([1 end]))
    fprintf(fid,'**Grid warning:** at least one selected value is on a search boundary. Consider extending that side and revalidating on fresh seeds.\n\n');
end
fprintf(fid,'## Independent validation\n\n');
fprintf(fid,'| Model | Mean RMSE (deg) | Worst run RMSE (deg) | Max error (deg) | Raw sensor RMSE (deg) |\n');
fprintf(fid,'|---|---:|---:|---:|---:|\n');
for m = 1:M
    fprintf(fid,'| %s | %.6g | %.6g | %.6g | %.6g |\n',char(modelNames(m)),valMean(m),valWorst(m),valMax(m),valSensor(m));
end
if any(~isfinite(valMean))
    fprintf(fid,'\n**Validation failed:** nonfinite error; do not adopt these settings.\n');
elseif any(valMean > valSensor)
    fprintf(fid,'\n**Validation warning:** at least one model has a larger mean RMSE than the raw sensor. Investigate before adopting.\n');
end
fprintf(fid,'\n## Interpretation and limitations\n\n');
fprintf(fid,['The reference plant is a simulation proxy, not measured ground truth. ' ...
    'The reference model has an exact nominal dynamics match, which can favor it. ' ...
    'The simulated noise levels are measured on the rig (step 3) but modelled as white; the real disturbance and the sensor noise (10-tap moving average) are not white. ' ...
    'Q = q*sigma_d^2*B*B'' puts the same input disturbance into every model, so the same q means the same physical disturbance. ' ...
    'Q and R jointly affect the gain and can trade off, so the selected values are effective tuning parameters, not identified physical covariances. ' ...
    'A small nominal angle error does not establish hidden-state accuracy, closed-loop stability or holdover time. ' ...
    'Validate both controllers without jamming before conducting the independent holdover experiments.\n\n']);
fprintf(fid,'## Applying the setting\n\n');
fprintf(fid,'```matlab\nNS = noise_settings();\nQ = %.8g * NS.Q_kf(B);\nR = %.8g * NS.R_kf;\n```\n\n',qBest,RBest);
fprintf(fid,['Use these filter values for both controller types and all models, subject to validation. ' ...
    'Keep the plant noise (noise_settings.m) fixed and separate from the filter scales. The individual optima in best_per_model.csv are diagnostic only.\n\n']);
fprintf(fid,'## Files\n\n- all_trials.csv: every tuning trial (one row per model, pair and seed).\n');
fprintf(fid,'- sweep_summary.csv: per-model candidate statistics.\n- common_pair_summary.csv: common candidate ranking.\n- selected_settings.csv: selected pair.\n- best_per_model.csv: individual optima.\n- validation_trials.csv and validation_summary.csv: independent validation metrics.\n- validation_timeseries.csv: all validation samples.\n- model_metadata.csv and models/: model checks and exact input files.\n');
if exportAllTraces
    fprintf(fid,'- sweep_timeseries.csv: every sample of every tuning trial (can be large).\n');
else
    fprintf(fid,'- Full tuning time series were disabled; all trial metrics were retained.\n');
end

fprintf('\nSelected common setting: q = %.8g, R = %.8g\n',qBest,RBest);
disp(validationSummary);
if any(~isfinite(valMean)) || any(valMean > valSensor)
    warning('Review independent validation before adopting the selected setting.');
end
fprintf('Results saved in:\n%s\n',outDir);
end

%% Local helper functions
function S = readModel(file)
assert(isfile(file),'Missing model file: %s',file);
S = load(file);
fields = {'A','B','C','D','Ts'};
for i = 1:numel(fields)
    f = fields{i};
    assert(isfield(S,f),'Missing %s in %s',f,file);
    X = S.(f);
    assert(isnumeric(X) && isreal(X) && all(isfinite(X(:))), ...
        'Invalid numeric field %s in %s',f,file);
    S.(f) = double(X);
end
n = size(S.A,1);
assert(n>0 && isequal(size(S.A),[n n]) && isequal(size(S.B),[n 1]) && ...
    isequal(size(S.C),[1 n]) && isscalar(S.D) && isscalar(S.Ts) && S.Ts>0, ...
    'Expected discrete SISO matrices A,B,C,D and positive Ts in %s',file);
end

function data = makeData(plant,t,u,NS,seeds,angleLimit)
% Plant runs with the rig noise: input disturbance d and sensor noise v.
n = size(plant.A,1);
N = numel(t);
data = cell(numel(seeds),1);
for s = 1:numel(seeds)
    rng(seeds(s),'twister');
    d = NS.sigma_d*randn(1,N-1);
    v = sqrt(NS.R_v)*randn(N,1);
    x = zeros(n,1);
    y = zeros(N,1);
    y(1) = plant.C*x + plant.D*u(1);
    for k = 2:N
        x = plant.A*x + plant.B*(u(k-1) + d(k-1));
        y(k) = plant.C*x + plant.D*u(k);
    end
    assert(all(isfinite(y)) && max(abs(y)) <= angleLimit, ...
        ['Reference plant leaves the nominal angle envelope at seed %d. ' ...
         'Review model, units, input, physical noise or use a bounded common ' ...
         'closed-loop data set instead of tuning on an invalid trajectory.'],seeds(s));
    data{s} = struct('yTrue',y,'yMeas',y+v);
end
end

function [yhat,sigma,v] = estimate(S,data,u,q,r,NS)
n = size(S.A,1);
N = numel(u);
Q = q*NS.Q_kf(S.B);
r = r*NS.R_kf;
xhat = zeros(n,1);
P = eye(n);
yhat = nan(N,1); sigma = nan(N,1);
yhat(1) = S.C*xhat + S.D*u(1);
sigma(1) = sqrt(max(S.C*P*S.C',0));
for k = 2:N
    [xhat,P,yhat(k)] = Kalman_Filter_Predictor( ...
        S.A,S.B,S.C,S.D,Q,r,xhat,P,u(k-1),u(k),data.yMeas(k),true);
    if any(~isfinite(xhat)) || any(~isfinite(P(:))) || ~isfinite(yhat(k))
        yhat(k:end) = NaN;
        break;
    end
    sigma(k) = sqrt(max(S.C*P*S.C',0));
end
e = data.yTrue(2:end)-yhat(2:end);
eSensor = data.yTrue(2:end)-data.yMeas(2:end);
sensorRMSE = rad2deg(sqrt(mean(eSensor.^2)));
if any(~isfinite(e)) || any(~isfinite(sigma(2:end)))
    v = [Inf,Inf,sensorRMSE,NaN];
else
    v = [rad2deg(sqrt(mean(e.^2))),rad2deg(max(abs(e))),sensorRMSE, ...
        100*mean(abs(e)<=2*sigma(2:end))];
end
end

function T = trialTable(raw,modelNames)
T = table(reshape(modelNames(raw(:,1)),[],1),raw(:,2),raw(:,3),raw(:,4), ...
    raw(:,5),raw(:,6),raw(:,7),raw(:,8), 'VariableNames', ...
    {'Model','q','R','Seed','RMSE_deg','MaxError_deg','SensorRMSE_deg','Coverage2Sigma_pct'});
end

function appendTrace(file,model,q,r,seed,t,u,data,yhat,sigma)
N = numel(t);
T = table(repmat(model,N,1),repmat(q,N,1),repmat(r,N,1), ...
    repmat(seed,N,1),t,u,data.yTrue,data.yMeas,yhat,data.yTrue-yhat,sigma, ...
    'VariableNames',{'Model','q','R','Seed','Time_s','Input','TrueAngle_rad', ...
    'MeasuredAngle_rad','EstimatedAngle_rad','Error_rad','Sigma_rad'});
if isfile(file)
    writetable(T,file,'WriteMode','append','WriteVariableNames',false);
else
    writetable(T,file);
end
end
