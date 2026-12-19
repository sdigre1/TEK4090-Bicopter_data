function avail = jamming_mask(t, jam_start, jam_end)
%JAMMING_MASK  Which samples of the angle measurement reach the estimator.
%   avail = JAMMING_MASK(t, jam_start, jam_end) is true where the angle
%   measurement is available and false while it is jammed, that is for
%   jam_start <= t < jam_end. avail has the same size as t.
%
%   jam_end = Inf (or left out) jams until the end of the run, and
%   jam_start = Inf gives a run without jamming.
%
%   Used by the open-loop filter test (Test_Kalman_Filter_Jam.m, this
%   folder) and by the closed-loop simulation
%   (07_CL_validation_no_jamming/simulate_closed_loop.m), so both jam the
%   same way.

if nargin < 3 || isempty(jam_end)
    jam_end = Inf;
end
assert(jam_end >= jam_start, 'jamming_mask: jam_end comes before jam_start');

avail = ~(t >= jam_start & t < jam_end);

end
