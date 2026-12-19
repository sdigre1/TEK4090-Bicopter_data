function tune_lqr
% Nominal LQR tuning in the actual LQG loop, with fixed Kalman filter.
clc;
here=fileparts(mfilename('fullpath')); root=fileparts(here);
addpath(root); setup_paths(); addpath(here,'-begin');   % step folders: Kalman_Filter_Predictor is in 04_Kalman_Filter
assert(exist('Kalman_Filter_Predictor','file')==2, 'Missing Kalman_Filter_Predictor.m (04_Kalman_Filter).');
modelDir=fullfile(root,'01_ARX_identification');
names=["ARX1";"ARX2";"ARX3"];
Rvalues = [1e-6 3e-6 1e-5 3e-5 1e-4 3e-4 1e-3];   % R_LQR candidates, Q_LQR = C'C
% Noise measured on the rig in step 3 (noise_settings.m): the plant gets an
% input disturbance d ~ N(0,sigma_d^2), x(k+1) = A x + B (u + d), and sensor
% noise v ~ N(0,R_v). Each model's Kalman filter knows these levels:
% Q = sigma_d^2*B*B' with its own B, R = R_v. Only the model differs.
addpath(fullfile(root,'03_Parameter_estimation'));
NS = noise_settings();
Tsim=20; amplitude=deg2rad(6); frequency=NaN;   % reference: seeded random steps within +-6 deg, new path per seed (07_CL_validation_no_jamming/reference_path.m); frequency unused
uMax=15; thetaMax=0.3; % input limit = the identified range (+-15 PWM, 19 Dec runs); angle limit [rad]
trainSeeds = [1:10, 101:110];
valSeeds = 201:230;
exportAllTraces=false;   % 7 weights x 60 runs: the sweep traces would be ~100 MB. Validation traces are always written.
M=cell(3,1);
for m=1:3
    M{m}=load(fullfile(modelDir,char(names(m)+".mat")));
    s=M{m}; n=size(s.A,1);
    assert(isequal(size(s.A),[n n]) && isequal(size(s.B),[n 1]) && isequal(size(s.C),[1 n]) && isscalar(s.D) && s.D==0,'Expected SISO state-space with D=0.');
    assert(isscalar(s.Ts) && isfinite(s.Ts) && s.Ts>0 && all(isfinite([s.A(:);s.B(:);s.C(:)])),'Invalid model.');
end
p=M{1}; Ts=p.Ts; np=size(p.A,1);
assert(all(cellfun(@(s) abs(s.Ts-Ts)<1e-9,M)),'Sample times must match.');
t=(0:floor(Tsim/Ts+1e-9))'*Ts; N=numel(t);
ref=reference_path(t,trainSeeds(1));   % per-seed path, set again for every seed in runSweep
% Short folder names on purpose: Windows (and git) fail on paths longer than 260 characters.
out=fullfile(here,'results','LQR',['run_' char(datetime('now','Format','yyMMdd_HHmmss'))]);   % run_* is in .gitignore
mkdir(out); mkdir(fullfile(out,'models'));
for m=1:3
    f=char(names(m)+".mat"); copyfile(fullfile(modelDir,f),fullfile(out,'models',f));
end
copyfile([mfilename('fullpath') '.m'],out); copyfile(which('Kalman_Filter_Predictor'),out);
sigma_d=NS.sigma_d; R_v=NS.R_v;
settings=table(Ts,Tsim,amplitude,frequency,uMax,thetaMax,sigma_d,R_v);
writetable(settings,fullfile(out,'experiment_settings.csv'));
train=runSweep(Rvalues,trainSeeds,'sweep_timeseries.csv',exportAllTraces);
writetable(train,fullfile(out,'all_trials.csv'));
summary=summarize(train,Rvalues); writetable(summary,fullfile(out,'common_weight_summary.csv'));
fprintf('\nSweep over R_lqr (training seeds, all three models). Selected: the smallest tracking RMSE with no saturation, no angle violation and no failure.\n'); disp(summary(:,{'R_lqr','MeanTrackingRMSE_deg','MeanRMSControl','MaxRequestedInput','SaturationSamples','AngleViolations','Failures'}));
perModel=table();
for m=1:3
    s=summarize(train(train.Model==names(m),:),Rvalues); s.Model=repmat(names(m),height(s),1);
    perModel=[perModel;s]; %#ok<AGROW>
end
writetable(perModel,fullfile(out,'per_model_summary.csv'));
feasible = summary.Failures == 0 & ...
    summary.AngleViolations == 0 & ...
    summary.SaturationSamples == 0;
report=fopen(fullfile(out,'LQR_Tuning_Report.md'),'w'); assert(report>=0); cleanup=onCleanup(@() fclose(report));
fprintf(report,'# LQR tuning report\n\nNominal LQG simulations using ARX1 as common simulated plant. Q_LQR = C''C; R_LQR swept over %d positive values. Rig noise (step 3): input disturbance sigma_d = %.3g PWM, sensor R_v = %.3g rad^2; each model''s Kalman filter uses Q = sigma_d^2*B*B'' (own B) and R = R_v. Reference: seeded random steps within +/-%.3g deg (reference_path.m); duration %.3g s; input limit +/-%.3g; angle limit +/-%.3g rad. No jamming.\n\n',numel(Rvalues),NS.sigma_d,NS.R_v,rad2deg(amplitude),Tsim,uMax,thetaMax);
fprintf(report,'All candidates use identical noise sequences for each seed, not identical trajectories because control differs. LQR uses a constant-reference prefilter and saturated input; the applied input feeds the estimator. Failed designs and nonfinite trajectories are rejected. Selection requires zero angle violations, zero failed simulations and zero saturation samples on all tuning trials, then minimizes mean tracking RMSE; ties favor lower RMS input.\n\n');
if ~any(feasible)
    fprintf(report,'No common feasible weight was found. Inspect all_trials.csv and common_weight_summary.csv; do not deploy a weight from this sweep.\n');
    warning('No common feasible weight. Results saved in %s',out); return;
end
ranked=sortrows(summary(feasible,:),{'MeanTrackingRMSE_deg','MeanRMSControl','R_lqr'});
best=ranked(1,:); writetable(best,fullfile(out,'selected_settings.csv'));
val=runSweep(best.R_lqr,valSeeds,'validation_timeseries.csv',true);
writetable(val,fullfile(out,'validation_trials.csv'));
vs=table();
for m=1:3
    a=summarize(val(val.Model==names(m),:),best.R_lqr); a.Model=names(m); vs=[vs;a]; %#ok<AGROW>
end
writetable(vs,fullfile(out,'validation_summary.csv'));
gains=cell(3,1); Nr=zeros(3,1);
for m=1:3
    [gains{m},Nr(m)]=design(M{m},best.R_lqr);
end
R_lqr=best.R_lqr; save(fullfile(out,'selected_gains.mat'),'gains','Nr','names','R_lqr');
fprintf(report,'## Selected weight\n\nR_LQR = %.9g; Q_LQR = C''C. Training mean RMSE = %.6g deg; worst-run RMSE = %.6g deg; total saturation samples = %g; mean RMS input = %.6g.\n\n',best.R_lqr,best.MeanTrackingRMSE_deg,best.WorstRunRMSE_deg,best.SaturationSamples,best.MeanRMSControl);
fprintf(report,'## Independent validation\n\n| Model | Mean tracking RMSE (deg) | Worst run (deg) | Angle violations | Saturation samples | RMS input | Failures |\n|---|---:|---:|---:|---:|---:|---:|\n');
for m=1:3
    fprintf(report,'| %s | %.6g | %.6g | %g | %g | %.6g | %g |\n',char(vs.Model(m)),vs.MeanTrackingRMSE_deg(m),vs.WorstRunRMSE_deg(m),vs.AngleViolations(m),vs.SaturationSamples(m),vs.MeanRMSControl(m),vs.Failures(m));
end
if any(vs.Failures>0 | vs.AngleViolations>0 | vs.SaturationSamples>0), fprintf(report,'\n**Validation failed constraints or numerical checks: do not finalize.**\n'); end
fprintf(report,'\n## Limitations\n\nFinite simulations do not prove stability or holdover performance. ARX1 as plant favors its matching controller. Noise levels are measured on the rig (step 3) but modelled as white. The input limit +/-%.3g is the identification amplitude of the rig runs, not the actuator range. The reference prefilter targets constant references, not exact sinusoidal tracking. No jamming was used. R is optimal only within the tested grid and criterion.\n',uMax);
disp(best); disp(vs); fprintf('Results: %s\n',out);

    function T=runSweep(weights,seeds,traceName,exportTrace)
        rows=cell(3*numel(weights)*numel(seeds),1); ii=0; first=true;
        for j=1:numel(weights)
            for m=1:3
                s=M{m}; nx=size(s.A,1); designError="";
                try, [K,F,rho]=design(s,weights(j)); catch ME, designError=string(ME.message); K=[]; F=NaN; rho=NaN; end
                for seed=seeds
                    ref=reference_path(t,seed); rng(seed,'twister'); d=NS.sigma_d*randn(N,1); v=sqrt(NS.R_v)*randn(N,1);
                    y=nan(N,1); ym=y; yh=y; u=y; cmd=y; status=designError;
                    if strlength(status)==0
                        x=zeros(np,1); xh=zeros(nx,1); P=eye(nx); Q=NS.Q_kf(s.B);
                        try
                            for k=1:N
                                if k>1, x=p.A*x+p.B*(u(k-1)+d(k-1)); end
                                y(k)=p.C*x; ym(k)=y(k)+v(k);
                                if k>1
                                    [xh,P,yh(k)]=Kalman_Filter_Predictor(s.A,s.B,s.C,s.D,Q,NS.R_kf,xh,P,u(k-1),0,ym(k),true);
                                else, yh(k)=s.C*xh; end
                                cmd(k)=-K*xh+F*ref(k); u(k)=max(-uMax,min(uMax,cmd(k)));
                                if ~all(isfinite([x;xh;P(:);y(k);yh(k);cmd(k)])), error('Nonfinite simulation'); end
                            end
                        catch ME, status=string(ME.message); end
                    end
                    failed=strlength(status)>0;
                    if failed, metrics=nan(1,8); else
                        e=rad2deg(ref-y); ee=rad2deg(y-yh);
                        metrics=[sqrt(mean(e.^2)),max(abs(e)),sqrt(mean(ee.^2)),sqrt(mean(u.^2)),max(abs(u)),max(abs(cmd)),sum(abs(cmd)>uMax+1e-9),sum(abs(y)>thetaMax)];
                    end
                    ii=ii+1; rows{ii}=table(names(m),weights(j),seed,rho,failed,status,metrics(1),metrics(2),metrics(3),metrics(4),metrics(5),metrics(6),metrics(7),metrics(8), 'VariableNames',{'Model','R_lqr','Seed','NominalPoleRadius','Failed','Status','TrackingRMSE_deg','MaxTrackingError_deg','EstimationRMSE_deg','RMSControl','MaxAppliedInput','MaxRequestedInput','SaturationSamples','AngleViolations'});
                    if exportTrace
                        trace=table(repmat(names(m),N,1),repmat(weights(j),N,1),repmat(seed,N,1),t,ref,y,ym,yh,cmd,u,ref-y,y-yh,'VariableNames',{'Model','R_lqr','Seed','Time_s','Reference_rad','TrueAngle_rad','MeasuredAngle_rad','EstimatedAngle_rad','RequestedInput','AppliedInput','TrackingError_rad','EstimationError_rad'});
                        file=fullfile(out,traceName);
                        if first, writetable(trace,file); first=false; else, writetable(trace,file,'WriteMode','append','WriteVariableNames',false); end
                    end
                end
            end
            fprintf('Completed R = %.6g (%d/%d)\n',weights(j),j,numel(weights));
        end
        T=vertcat(rows{:});
    end
end

function [K,Nr,rho]=design(s,R)
[K,~,~]=dlqr(s.A,s.B,s.C'*s.C,R);
Acl=s.A-s.B*K; rho=max(abs(eig(Acl)));
assert(isfinite(rho) && rho<1,'Nominal LQR poles not strictly inside unit circle.');
g=s.C*((eye(size(s.A))-Acl)\s.B);
assert(isfinite(g) && abs(g)>1e-12,'Invalid reference prefilter gain.');
Nr=1/g;
end

function T=summarize(raw,weights)
rows=cell(numel(weights),1);
for j=1:numel(weights)
    a=raw(raw.R_lqr==weights(j),:); good=a(~a.Failed,:);
    if isempty(good), v=nan(1,9); else
        ms=unique(good.Model); mm=zeros(numel(ms),1);
        for k=1:numel(ms), mm(k)=mean(good.TrackingRMSE_deg(good.Model==ms(k))); end
        v=[mean(good.TrackingRMSE_deg),max(mm),max(good.TrackingRMSE_deg),max(good.MaxTrackingError_deg),mean(good.RMSControl),max(good.MaxAppliedInput),max(good.MaxRequestedInput),sum(good.SaturationSamples),sum(good.AngleViolations)];
    end
    rows{j}=table(weights(j),height(a),sum(a.Failed),v(1),v(2),v(3),v(4),v(5),v(6),v(7),v(8),v(9),'VariableNames',{'R_lqr','Trials','Failures','MeanTrackingRMSE_deg','WorstModelMeanRMSE_deg','WorstRunRMSE_deg','MaxTrackingError_deg','MeanRMSControl','MaxAppliedInput','MaxRequestedInput','SaturationSamples','AngleViolations'});
end
T=vertcat(rows{:});
end
