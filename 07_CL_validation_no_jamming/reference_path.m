function r = reference_path(t, seed, opts)
%REFERENCE_PATH Seeded random step reference for every closed-loop run.
%   r = REFERENCE_PATH(t, seed) is a piecewise-constant angle reference
%   [rad] with the size of t [s]. It is 0 for the first t_first seconds,
%   then jumps to a new random level every hold_min..hold_max seconds.
%   Levels are uniform in +-amp_deg and at least min_step_deg away from the
%   previous level. There is always a step at t_jam (5 s, the jam start of
%   steps 8-10), whether or not the run is jammed, so a jammed run and its
%   unjammed twin follow the same path.
%
%   The path depends only on seed, through its own random stream, so it
%   does not change the noise drawn with rng(seed): every model and
%   controller sees the same path and the same noise for the same seed.
%   The controllers only know the current value (no preview).
%
%   Why: with the old 2 deg sine a model's gain error was ~0.8 deg at most,
%   smaller than the noise, so jamming showed no model effect (19 Dec).
%   With steps of a few degrees a jammed predictor's gain error becomes
%   visible (ARX3 DC ratio 0.61 -> ~3 deg offset on a 5 deg level).
%   amp_deg 5, not 6 (20 Dec): at 6 deg the unjammed ARX3 MPC loop broke the
%   0.3 rad angle limit in 1 of 30 seeds (max 17.8 deg), so the no-jam
%   baseline was not clean.
%
%   opts (optional struct), defaults:
%       amp_deg = 5, hold_min = 1.5, hold_max = 3, min_step_deg = 2,
%       t_first = 1, t_jam = 5

d = struct('amp_deg', 5, 'hold_min', 1.5, 'hold_max', 3, ...
           'min_step_deg', 2, 't_first', 1, 't_jam', 5);
if nargin >= 3 && ~isempty(opts)
    f = fieldnames(opts);
    for i = 1:numel(f), d.(f{i}) = opts.(f{i}); end
end

rs = RandStream('mt19937ar', 'Seed', mod(seed, 2^32 - 1) + 1);   % own stream
T  = max(t(:));

% Change times: random holds from t_first, plus one exactly at t_jam.
% Random change times closer than hold_min/2 to t_jam are dropped.
tc = d.t_first;
while tc(end) < T
    tc(end+1) = tc(end) + d.hold_min + (d.hold_max - d.hold_min) * rand(rs); %#ok<AGROW>
end
tc = tc(abs(tc - d.t_jam) >= d.hold_min/2);
tc = sort([tc, d.t_jam]);
tc = tc(tc < T);

% A new level at every change time
lev  = zeros(size(tc));
prev = 0;
for i = 1:numel(tc)
    for tries = 1:100
        x = d.amp_deg * (2*rand(rs) - 1);
        if abs(x - prev) >= d.min_step_deg, break; end
    end
    lev(i) = x;  prev = x;
end

% Sample on t
r = zeros(size(t));
for i = 1:numel(tc)
    r(t >= tc(i) - 1e-9) = deg2rad(lev(i));
end

end
