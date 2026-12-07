function d = clearanceTrajectory(M, pts, t, obstacleMask)
%CLEARANCETRAJECTORY Signed clearance along a time-parameterised trajectory.
%
%   d = CLEARANCETRAJECTORY(M,pts,t) with pts N-by-3 and t N-by-1 returns
%   the same N-by-K signed surface clearances as evaluating
%       clearanceEach(M,pts(k,:),t(k))
%   for every k, but evaluates one obstacle over the complete trajectory at a
%   time. This avoids recomputing the state of every obstacle at every path
%   sample.
%
%   d = CLEARANCETRAJECTORY(M,pts,t,obstacleMask) computes only obstacles
%   selected by a K-element logical mask. Unselected columns remain +Inf so
%   the output shape and min-clearance semantics are unchanged.
%
%   Negative clearance means penetration; inactive obstacles are +Inf.
%
% IMPORTANT: the lifecycle, motion, extent and distance formulas intentionally
% mirror obsState.m and clearanceEach.m. This function is an evaluation-speed
% implementation only; it must not change benchmark semantics.

C = dynCodes();
pts = reshape(pts,[],3);
N = size(pts,1);
K = numel(M.obs_class);

t = t(:);
if isscalar(t)
    t = repmat(t,N,1);
elseif numel(t) ~= N
    error('clearanceTrajectory:timeSize', ...
        't must be scalar or contain one time per trajectory point.');
end

if nargin < 4 || isempty(obstacleMask)
    obstacleMask = true(K,1);
else
    obstacleMask = logical(obstacleMask(:));
    if numel(obstacleMask) ~= K
        error('clearanceTrajectory:maskSize', ...
            'obstacleMask must contain one logical value per obstacle.');
    end
end

% obsState() applies periodic wrapping before lifecycle/motion/extent laws.
tEval = t;
if isfield(M,'time_periodic') && logical(M.time_periodic) && ...
        isfield(M,'T_horizon') && isfinite(M.T_horizon) && M.T_horizon > 0
    tEval = mod(tEval,M.T_horizon);
end

d = inf(N,K);
if N == 0 || K == 0
    return;
end

for i = find(obstacleMask(:)')
    ti = tEval;
    tOn = M.obs_win(i,1);
    tOff = M.obs_win(i,2);

    % ---------------------------------------------------------- lifecycle
    active = true(N,1);
    switch M.obs_life(i)
        case C.life.onset
            active = ti >= tOn;
        case C.life.window
            active = ti >= tOn & ti <= tOff;
        case C.life.intermittent
            per = max(M.obs_duty(i,1),eps);
            frac = M.obs_duty(i,2);
            active = mod(ti,per) < per*frac;
    end

    % -------------------------------------------------------------- motion
    if M.obs_life(i) == C.life.onset || M.obs_life(i) == C.life.window
        t0 = tOn;
    else
        t0 = 0;
    end
    tr = max(ti-t0,0);

    p0 = M.obs_p0(i,:);
    c = repmat(p0,N,1);

    switch M.obs_motion(i)
        case C.motion.linear
            c = repmat(p0,N,1) + tr.*M.obs_vel(i,:);
            switch M.obs_bound(i)
                case C.bound.reflect
                    c = reflectRows(c, ...
                        [M.xmin M.ymin M.zmin], ...
                        [M.xmax M.ymax M.zmax]);
                case C.bound.wrap
                    lo = [M.xmin M.ymin M.zmin];
                    hi = [M.xmax M.ymax M.zmax];
                    span = hi-lo;
                    c = lo + mod(c-lo,span);
                case C.bound.expire
                    raw = repmat(p0,N,1) + tr.*M.obs_vel(i,:);
                    inside = raw(:,1) >= M.xmin & raw(:,1) <= M.xmax & ...
                             raw(:,2) >= M.ymin & raw(:,2) <= M.ymax & ...
                             raw(:,3) >= M.zmin & raw(:,3) <= M.zmax;
                    active = active & inside;
            end

        case C.motion.waypoint
            w = squeeze(M.obs_wpts(i,:,:));
            w = reshape(w,[],3);
            c = alongPolylineRows(w,M.obs_speed(i),tr);

        case C.motion.orbit
            w = 2*pi/max(M.obs_T(i),eps);
            R = M.obs_orbit_r(i);
            ph = M.obs_phi(i);
            c(:,1) = p0(1) + R*cos(w.*tr + ph);
            c(:,2) = p0(2) + R*sin(w.*tr + ph);
    end

    % -------------------------------------------------------------- extent
    rMin = M.obs_r(i,1);
    rMax = M.obs_r(i,2);
    r = repmat(rMin,N,1);

    switch M.obs_extent(i)
        case C.extent.const
            r(:) = rMax;

        case C.extent.breathe
            T = max(M.obs_T(i),eps);
            r = rMin + (rMax-rMin) .* ...
                (1 + sin(2*pi*ti./T + M.obs_phi(i)))/2;

        case C.extent.grow
            dtOn = max(ti-tOn,0);
            tau = max(M.obs_tau(i),eps);
            r = rMin + (rMax-rMin) .* (1-exp(-dtOn./tau));

        case C.extent.pulse
            dtOn = max(ti-tOn,0);
            per = M.obs_duty(i,1);
            if M.obs_life(i) == C.life.intermittent && per > 0
                dtOn = mod(ti,max(per,eps));
            end
            tau = max(M.obs_tau(i),eps);
            s = (dtOn./tau).*exp(1-dtOn./tau);
            r = rMin + (rMax-rMin).*min(max(s,0),1);
    end

    % ------------------------------------------------------------- distance
    di = inf(N,1);
    switch M.obs_shape(i)
        case C.shape.sphere
            delta = pts-c;
            di = sqrt(sum(delta.^2,2))-r;

        case {C.shape.column,C.shape.slab,C.shape.tube}
            delta = pts(:,1:2)-c(:,1:2);
            dxy = sqrt(sum(delta.^2,2))-r;
            dz = max(M.obs_z(i,1)-pts(:,3), ...
                     pts(:,3)-M.obs_z(i,2));
            di = boxCombineRows(dxy,dz);

        case C.shape.prism
            half = M.obs_ext(i,:)/2;
            q = abs(pts-c)-half;
            dxy = sqrt(sum(max(q(:,1:2),0).^2,2)) + ...
                  min(max(q(:,1:2),[],2),0);
            di = boxCombineRows(dxy,q(:,3));
    end

    di(~active) = Inf;
    d(:,i) = di;
end
end

function q = reflectRows(p,lo,hi)
span = hi-lo;
q = mod(p-lo,2*span);
over = q > span;
for j = 1:3
    jj = over(:,j);
    q(jj,j) = 2*span(j)-q(jj,j);
end
q = lo+q;
end

function pos = alongPolylineRows(w,speed,t)
% Vector-time equivalent of obsState.m/alongPolyline().
w = w(~any(isnan(w),2),:);
N = numel(t);
if isempty(w)
    pos = zeros(N,3);
    return;
end
if size(w,1) == 1
    pos = repmat(w(1,:),N,1);
    return;
end

seg = sqrt(sum(diff(w,1,1).^2,2));
cum = [0;cumsum(seg)];
s = min(max(speed*t,0),cum(end));

% Reproduce "find(cum <= s,1,'last')", including repeated zero-length
% segments, without one MATLAB function call per trajectory sample.
idx = ones(N,1);
for j = 2:numel(cum)
    idx(s >= cum(j)) = j;
end
idx = min(max(idx,1),numel(seg));

segHere = seg(idx);
f = zeros(N,1);
nz = segHere > 0;
lin = sub2ind(size(w),idx,repmat(1,N,1)); %#ok<NASGU>
base = w(idx,:);
next = w(idx+1,:);
f(nz) = (s(nz)-cum(idx(nz)))./segHere(nz);
pos = base + f.*(next-base);
end

function s = boxCombineRows(dLat,dVert)
outside = sqrt(max(dLat,0).^2 + max(dVert,0).^2);
inside = min(max(dLat,dVert),0);
s = outside+inside;
end
