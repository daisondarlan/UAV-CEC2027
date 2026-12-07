function [J3, perPoint] = pathRisk(M, path, times, useSensing, lam)
%PATHRISK Third objective: obstacle risk of a time-parameterised path.
%
%   [J3, perPoint] = PATHRISK(M, path, times, useSensing, lam)
%
%   path       N-by-3 waypoints
%   times      N-by-1 arrival times (see pathTimes)
%   useSensing true  -> score only against obstacles the UAV could see at
%                       each instant (what the PLANNER optimises)
%              false -> score against the true obstacle set (what the
%                       BENCHMARK reports).  Default false.
%   lam        [lam_max lam_mean], default [0.5 0.5]
%
%   Per-point risk is 0 at clearance >= d_safe, rises quadratically to 1 at
%   contact, and continues linearly to 2 deep inside an obstacle, so a path
%   that cuts through is always separated from one that merely grazes.

if nargin < 4 || isempty(useSensing), useSensing = false; end
if nargin < 5 || isempty(lam),        lam = [0.5 0.5];    end

path  = reshape(path, [], 3);
times = times(:);
N     = size(path,1);
perPoint = zeros(N,1);

% Evaluate obstacle state/clearance across the complete trajectory in one
% vectorized pass. testClearanceTrajectory.m verifies this is numerically
% identical to calling clearanceEach(M,path(k,:),times(k)) point-by-point.
d = clearanceTrajectory(M,path,times);

if useSensing
    % Sensing semantics remain point-specific. This mode is used only by the
    % diagnostic online/sensing extension, not the headline PlatEMO track.
    for k = 1:N
        vis = senseObs(M,times(k),path(k,:));
        d(k,~vis(:)') = Inf;
    end
end

cl = min(d,[],2);
perPoint = riskFromClearance(cl,M.d_safe);
J3 = lam(1)*max(perPoint) + lam(2)*mean(perPoint);
end

function q = riskFromClearance(cl,d_safe)
d_safe = max(d_safe,eps);
q = zeros(size(cl));

mid = cl < d_safe & cl >= 0;
q(mid) = (1-cl(mid)/d_safe).^2;

inside = cl < 0;
q(inside) = 1 + min(-cl(inside)/d_safe,1);
end
