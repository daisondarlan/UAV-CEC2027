function [c, r, active] = obsState(M, t)
%OBSSTATE Obstacle centres, radii and lifecycle mask at time t.
%
%   [c, r, active] = OBSSTATE(M, t) where M is an instance struct (or an
%   obstacle set carrying the same obs_* fields plus the box bounds).
%
%   c      K-by-3 centres
%   r      K-by-1 effective radii
%   active K-by-1 logical
%
%   Closed form in t - nothing here is stochastic and nothing depends on
%   call order, so an instance evaluates identically in MATLAB and Python.
%   Random walks are pre-sampled into polylines at generation time.

C = dynCodes();
K = numel(M.obs_class);

% Physical scenario time is periodic in benchmark v2. This keeps candidate
% flight time consistent with PlatEMO's repeated environment-state cycle:
% t = T_horizon is the same state as t = 0, t = T_horizon+7 is t = 7, etc.
if isfield(M,'time_periodic') && logical(M.time_periodic) && ...
        isfield(M,'T_horizon') && isfinite(M.T_horizon) && M.T_horizon > 0
    t = mod(t,M.T_horizon);
end

% ------------------------------------------------------------ lifecycle
active = true(K,1);
t_on  = M.obs_win(:,1);
t_off = M.obs_win(:,2);

m = M.obs_life == C.life.onset;         active(m) = t >= t_on(m);
m = M.obs_life == C.life.window;        active(m) = t >= t_on(m) & t <= t_off(m);
m = M.obs_life == C.life.intermittent;
if any(m)
    per  = max(M.obs_duty(m,1), eps);
    frac = M.obs_duty(m,2);
    active(m) = mod(t, per) < per .* frac;
end

% ---------------------------------------------------------------- motion
% An obstacle that appears at t_on starts MOVING at t_on, not at t = 0.
% Without this a sudden-appearance UAV has already flown out of the box by the
% time it switches on, and the intrusion class silently never occurs.
t0 = zeros(K,1);
onsetLike = M.obs_life == C.life.onset | M.obs_life == C.life.window;
t0(onsetLike) = t_on(onsetLike);
tr = max(t - t0, 0);

c = M.obs_p0;

m = M.obs_motion == C.motion.linear;
if any(m)
    cm = M.obs_p0(m,:) + M.obs_vel(m,:) .* tr(m);
    lo = [M.xmin M.ymin M.zmin];
    hi = [M.xmax M.ymax M.zmax];
    b  = M.obs_bound(m);

    ref = b == C.bound.reflect;
    if any(ref), cm(ref,:) = reflectBox(cm(ref,:), lo, hi); end

    wr = b == C.bound.wrap;
    if any(wr)
        span = hi - lo;
        cm(wr,:) = lo + mod(cm(wr,:) - lo, span);
    end
    c(m,:) = cm;
end

m = find(M.obs_motion == C.motion.waypoint);
for ii = 1:numel(m)
    i = m(ii);
    c(i,:) = alongPolyline(squeeze(M.obs_wpts(i,:,:)), M.obs_speed(i), tr(i));
end

m = M.obs_motion == C.motion.orbit;
if any(m)
    w  = 2*pi ./ max(M.obs_T(m), eps);
    R  = M.obs_orbit_r(m);
    ph = M.obs_phi(m);
    c(m,1) = M.obs_p0(m,1) + R .* cos(w.*tr(m) + ph);
    c(m,2) = M.obs_p0(m,2) + R .* sin(w.*tr(m) + ph);
end

% 'expire' obstacles that have left the box stay gone
m = M.obs_bound == C.bound.expire & M.obs_motion == C.motion.linear;
if any(m)
    cc = M.obs_p0(m,:) + M.obs_vel(m,:) .* tr(m);
    inside = cc(:,1) >= M.xmin & cc(:,1) <= M.xmax & ...
             cc(:,2) >= M.ymin & cc(:,2) <= M.ymax & ...
             cc(:,3) >= M.zmin & cc(:,3) <= M.zmax;
    active(m) = active(m) & inside;
end

% ---------------------------------------------------------------- extent
r_min = M.obs_r(:,1);
r_max = M.obs_r(:,2);
r = r_min;

m = M.obs_extent == C.extent.const;     r(m) = r_max(m);

m = M.obs_extent == C.extent.breathe;   % DKGPM eq. (9)
if any(m)
    T = max(M.obs_T(m), eps);
    r(m) = r_min(m) + (r_max(m)-r_min(m)) .* ...
           (1 + sin(2*pi*t./T + M.obs_phi(m)))/2;
end

m = M.obs_extent == C.extent.grow;      % monotone saturating: wildfire, spill
if any(m)
    dt_on = max(t - t_on(m), 0);
    tau   = max(M.obs_tau(m), eps);
    r(m)  = r_min(m) + (r_max(m)-r_min(m)) .* (1 - exp(-dt_on./tau));
end

m = M.obs_extent == C.extent.pulse;     % rise to r_max at t_on+tau, then decay
if any(m)
    % an intermittent pulse restarts each duty period, so a crane that closes a
    % gap every 60 s sweeps shut each time instead of decaying away after the
    % first event
    per   = M.obs_duty(m,1);
    inter = M.obs_life(m) == C.life.intermittent;
    dt_on = max(t - t_on(m), 0);
    rep   = inter & per > 0;
    if any(rep)
        dtr = mod(t, max(per, eps));
        dt_on(rep) = dtr(rep);
    end
    tau   = max(M.obs_tau(m), eps);
    s     = (dt_on./tau) .* exp(1 - dt_on./tau);
    r(m)  = r_min(m) + (r_max(m)-r_min(m)) .* min(max(s,0),1);
end
end

% ======================================================================

function q = reflectBox(p, lo, hi)
span  = hi - lo;
spanR = repmat(span, size(p,1), 1);
q = mod(p - repmat(lo, size(p,1), 1), 2*spanR);
over = q > spanR;
q(over) = 2*spanR(over) - q(over);
q = repmat(lo, size(p,1), 1) + q;
end

function pos = alongPolyline(w, speed, t)
%ALONGPOLYLINE Position after travelling speed*t along a NaN-padded polyline.
w = w(~any(isnan(w),2), :);
if isempty(w),      pos = [0 0 0]; return; end
if size(w,1) == 1,  pos = w(1,:);  return; end
seg = sqrt(sum(diff(w,1,1).^2, 2));
cum = [0; cumsum(seg)];
s   = min(max(speed*t, 0), cum(end));
i   = find(cum <= s, 1, 'last');
i   = min(max(i,1), numel(seg));
f   = 0;
if seg(i) > 0, f = (s - cum(i)) / seg(i); end
pos = w(i,:) + f * (w(i+1,:) - w(i,:));
end
