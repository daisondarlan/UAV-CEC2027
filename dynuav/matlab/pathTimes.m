function t = pathTimes(path, v_cruise, t0)
%PATHTIMES Arrival time at each waypoint under a constant cruise speed.
%
%   t = PATHTIMES(path, v_cruise, t0)
%
%   This is the single change that turns the 2025 static benchmark into a
%   dynamic one. In the published version a path is a purely geometric curve
%   - the B-spline parameter is discarded, so there is no way to ask where
%   the UAV is at a given moment. Every moving-obstacle mechanic needs that
%   answer.
%
%   Constant cruise speed adds no decision variables and keeps the encoding
%   comparable with the published baselines. Per-segment speed as extra
%   decision variables is the richer variant; keep it behind a flag so the
%   two suites stay comparable.

if nargin < 3 || isempty(t0), t0 = 0; end
path = reshape(path, [], 3);
seg  = sqrt(sum(diff(path,1,1).^2, 2));
t    = t0 + [0; cumsum(seg)] / max(v_cruise, eps);
end
