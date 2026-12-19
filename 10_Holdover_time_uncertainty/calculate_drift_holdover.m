function [T, censored, drift] = calculate_drift_holdover(sim, sim_ref, delta)
%CALCULATE_DRIFT_HOLDOVER Holdover time measured against the unjammed twin.
%   [T, censored, drift] = CALCULATE_DRIFT_HOLDOVER(sim, sim_ref, delta)
%   compares a jammed run sim with sim_ref, the same model, controller and
%   seed (same noise, same reference) without jamming. Up to the jam start
%   the two runs are identical; after it they differ only because the
%   jammed Kalman filter predicts instead of measuring. So
%
%       drift(k) = |theta_jammed(k) - theta_unjammed(k)|   [rad]
%
%   is the cost of the jam alone. Model error that was already there
%   before the jam (for example a gain offset) is in both runs and cancels.
%
%   T(i) is the time from the jam start until drift first exceeds delta(i)
%   [rad], for every threshold in the vector delta. If it never does, T(i)
%   is the remaining run time and censored(i) is true (right-censored, as
%   for calculate_holdover_time.m).

jam_index = find(~sim.measurement_available, 1, 'first');
assert(~isempty(jam_index), 'calculate_drift_holdover: sim has no jamming.');
assert(all(sim_ref.measurement_available), 'calculate_drift_holdover: sim_ref must be unjammed.');
assert(numel(sim.t) == numel(sim_ref.t), 'calculate_drift_holdover: runs differ in length.');

drift = abs(sim.y_true(:) - sim_ref.y_true(:));
pre = drift(1:jam_index-1);
if any(pre > 1e-9)
    warning('calculate_drift_holdover: runs differ before the jam (max %.3g rad). Same seed and settings?', max(pre));
end

T = zeros(size(delta));  censored = false(size(delta));
for i = 1:numel(delta)
    k = find(drift(jam_index:end) > delta(i), 1, 'first');
    if isempty(k)
        T(i) = sim.t(end) - sim.t(jam_index);  censored(i) = true;
    else
        T(i) = sim.t(jam_index + k - 1) - sim.t(jam_index);
    end
end
end
