function [holdover_time,status] = calculate_holdover_time(sim)

%% Identify unacceptable operation

failure = sim.angle_violation | ...
    sim.input_violation | ...
    sim.numerical_failure | ...
    sim.solver_failure;

%% Find start of jamming

jam_index = find(~sim.measurement_available,1,'first');


%% Check if jamming was introduced

if isempty(jam_index)

    holdover_time = NaN;

    status = "No jamming";

    return;

end


%% Check performance before jamming

if any(failure(1:jam_index-1))

    holdover_time = NaN;

    status = "Failed before jamming";

    return;

end


%% Find first failure during jamming

failure_index = find( ...
    failure & ~sim.measurement_available, ...
    1,'first');


%% Calculate holdover time

if isempty(failure_index)

    holdover_time = sim.t(end) - sim.t(jam_index);

    status = "No failure observed";

else

    holdover_time = sim.t(failure_index) ...
        - sim.t(jam_index);

    status = "Failed during jamming";

end

end