%% Setup
data = detrend(data);
optP = arxOptions('Focus','prediction');

%% Fine noise sweep, find the values for 70 % and 60 %
for a = [0.05 0.08 0.10 0.12 0.15 0.20 0.25 0.30]
    rng(0)
    dn   = data;
    dn.y = data.y + a*std(data.y)*randn(size(data.y));
    Gn   = arx(detrend(dn), [8 8 1], optP);
    fprintf('noise=%.2f x std   fit=%5.2f %%\n', a, Gn.Report.Fit.FitPercent);
end

%% Three models, all Ts = 0.01, all nk = 1
G1 = arx(data, [16 16 1], optP)                    % 77.07 %

rng(0); dn2 = data; dn2.y = data.y + 0.10*std(data.y)*randn(size(data.y));
G2 = arx(detrend(dn2), [8 8 1], optP)              % 70.48 %

rng(0); dn3 = data; dn3.y = data.y + 0.25*std(data.y)*randn(size(data.y));
G3 = arx(detrend(dn3), [8 8 1], optP)              % 60.65 %