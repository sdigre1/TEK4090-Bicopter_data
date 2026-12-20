%% Compute_impulse_error: impulse-response error eta_g and DC ratio kappa
% Paper eq. (8) (Section II, "Model quality"), Table I:
%   eta_g = sum_j |g_j - ghat_j| / sum_j |g_j|
%   kappa = sum_j ghat_j / sum_j g_j
% with the Markov parameters g_j = C A^(j-1) B of ARX1 (the plant G in the
% simulations) and ghat_j of the model compared with it. Markov parameters
% do not depend on the state coordinates, so the models can be compared
% even though their state-space realisations differ.
% The sums over j >= 1 are taken over n_imp samples; the script checks that
% the tail left out is negligible.
%
% Also prints sum|g_j| and sum g_j of ARX1 in deg/PWM, used in the paper's
% results (bound on the angle a +-u_max input can cause, DC gain).
%
% Reads only:  ARX1.mat, ARX2.mat, ARX3.mat, ARX_ladder.mat
%              (../01_ARX_identification/, written by step 1).
% Writes only: figures/ARX_impulse_error.csv (ARX1-3) and
%              figures/ARX_ladder_impulse_error.csv (all 51 ladder models).
%
% Written without MATLAB access (checked with the same formulas in Python
% on the saved A, B, C: eta_g 0 / 0.917 / 1.485, kappa 1 / 1.049 / 0.612).

%% Settings
repo    = repo_root();                     % any current folder works
here    = fullfile(repo, '02_ARX_quality_models');
mdir    = fullfile(repo, '01_ARX_identification');
out_dir = fullfile(here, 'figures');
n_imp   = 5000;                            % samples of the impulse response (50 s at Ts = 0.01 s)
tail_tol = 1e-9;                           % warn if the tail is larger than this (relative)
to_deg  = 180/pi;

if ~exist(out_dir, 'dir'), mkdir(out_dir); end

%% ARX1-3
names = {'ARX1', 'ARX2', 'ARX3'};
M = cell(1, 3);
for i = 1:3
    M{i} = load(fullfile(mdir, [names{i} '.mat']), 'A', 'B', 'C', 'noise_factor');
end
g1 = markov(M{1}, n_imp);
check_tail(g1, tail_tol, 'ARX1');

noise_factor = zeros(3,1);  eta_g = zeros(3,1);  kappa = zeros(3,1);  rho = zeros(3,1);
for i = 1:3
    gi = markov(M{i}, n_imp);
    check_tail(gi, tail_tol, names{i});
    noise_factor(i) = M{i}.noise_factor;
    eta_g(i) = sum(abs(g1 - gi)) / sum(abs(g1));
    kappa(i) = sum(gi) / sum(g1);
    rho(i)   = max(abs(eig(M{i}.A)));
end
T = table(names(:), noise_factor, eta_g, kappa, rho, ...
    'VariableNames', {'model', 'noise_factor', 'eta_g', 'kappa', 'rho'});
writetable(T, fullfile(out_dir, 'ARX_impulse_error.csv'));

fprintf('\nImpulse-response error and DC ratio against ARX1 (paper eq. (8), Table I)\n');
fprintf('%-6s %8s %8s %8s %8s\n', 'model', 'alpha', 'eta_g', 'kappa', 'rho');
for i = 1:3
    fprintf('%-6s %8.2f %8.3f %8.3f %8.3f\n', names{i}, noise_factor(i), eta_g(i), kappa(i), rho(i));
end
fprintf('\nARX1: sum|g_j| = %.3f deg/PWM, sum g_j = %.3f deg/PWM (DC gain)\n', ...
    sum(abs(g1))*to_deg, sum(g1)*to_deg);

%% Ladder (51 models)
f_lad = fullfile(mdir, 'ARX_ladder.mat');
if isfile(f_lad)
    LD = load(f_lad, 'ladder');
    L  = LD.ladder;
    n  = numel(L);
    lad_eta = zeros(n,1);  lad_kappa = zeros(n,1);
    for k = 1:n
        gk = markov(L(k), n_imp);
        lad_eta(k)   = sum(abs(g1 - gk)) / sum(abs(g1));
        lad_kappa(k) = sum(gk) / sum(g1);
    end
    TL = table(string([L.name])', [L.level]', [L.noise_factor]', [L.noise_seed]', ...
        [L.fit_ref_sim]', [L.dc_ratio]', lad_eta, lad_kappa, ...
        'VariableNames', {'name', 'level', 'noise_factor', 'noise_seed', ...
        'fit_ref_sim', 'dc_ratio', 'eta_g', 'kappa'});
    writetable(TL, fullfile(out_dir, 'ARX_ladder_impulse_error.csv'));

    fprintf('\nLadder: mean eta_g per noise level (min-max over the seeds)\n');
    fprintf('%6s %8s %8s %18s\n', 'alpha', 'fit %', 'eta_g', 'range');
    lv = unique(TL.noise_factor);
    for j = 1:numel(lv)
        s = TL.noise_factor == lv(j);
        fprintf('%6.2f %8.1f %8.2f    [%5.2f %5.2f]\n', lv(j), mean(TL.fit_ref_sim(s)), ...
            mean(TL.eta_g(s)), min(TL.eta_g(s)), max(TL.eta_g(s)));
    end
else
    fprintf('\n%s not found, ladder skipped.\n', f_lad);
end
fprintf('\nSaved in %s\n', out_dir);

%% Local functions
function g = markov(m, n)
% Markov parameters g_j = C A^(j-1) B, j = 1..n (SISO).
    A = m.A;  B = m.B(:);  C = m.C(:)';
    g = zeros(n, 1);
    x = B;
    for j = 1:n
        g(j) = C * x;
        x = A * x;
    end
end

function check_tail(g, tol, name)
% The sums run to n_imp only: warn if the last 10 % still matter.
    n = numel(g);
    tail = sum(abs(g(round(0.9*n):end))) / sum(abs(g));
    if tail > tol
        warning('Compute_impulse_error:tail', ...
            '%s: impulse response not decayed (tail %.2g), increase n_imp.', name, tail);
    end
end

function root = repo_root()
% Repo root: the folder that holds setup_paths.m.
% Looked for from this file's folder, then the file open in the editor,
% then the current folder, so the script runs with any current folder.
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
