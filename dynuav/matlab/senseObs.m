function vis = senseObs(M, t, uavPos)
%SENSEOBS Which obstacles the planner may use at time t.
%
%   vis = SENSEOBS(M, t, uavPos) returns a K-by-1 logical mask: obstacles
%   that both exist at time t and lie within M.R_sense of the UAV.
%
%   M.R_sense = Inf reproduces the fully-observable setting, which is what
%   the published static suite and most dynamic UAV papers assume. Keep Inf
%   as the baseline value so a finite sensing radius is a deliberate,
%   separately-reported condition rather than a silent change of problem.
%
%   IMPORTANT for the benchmark harness: with a finite R_sense the planner
%   optimises against the SENSED obstacle set while the benchmark must score
%   against the TRUE one. Pass this mask to the objective evaluation, and
%   score with no mask. Those two numbers are not the same, and the gap
%   between them is the interesting quantity.

vis = false(numel(M.obs_class),1);
[~, ~, active] = obsState(M, t);

if ~isfinite(M.R_sense)
    vis = active;
    return;
end

d = clearanceEach(M, uavPos(:)', t);   % 1-by-K, Inf where inactive
vis = active & (d(:) <= M.R_sense);
end
