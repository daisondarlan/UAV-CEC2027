function d = clearanceEach(M, pts, t)
%CLEARANCEEACH Signed clearance from each point to EACH obstacle at time t.
%
%   d = CLEARANCEEACH(M, pts, t) with pts N-by-3 returns an N-by-K matrix.
%   Negative means the point is inside that obstacle. Inactive obstacles are
%   +Inf.
%
%   Distance is to the obstacle SURFACE, not its centre. This matters: a
%   ground-anchored column has its centre at z = 0 but may extend to z = 500,
%   so a centre-to-point distance would hide a column the UAV is flying
%   straight at.

C = dynCodes();
pts = reshape(pts, [], 3);
N = size(pts,1);
K = numel(M.obs_class);
[c, r, active] = obsState(M, t);

d = inf(N, K);
for i = find(active(:)')
    switch M.obs_shape(i)
        case C.shape.sphere
            d(:,i) = sqrt(sum((pts - repmat(c(i,:), N, 1)).^2, 2)) - r(i);

        case {C.shape.column, C.shape.slab, C.shape.tube}
            dxy = sqrt(sum((pts(:,1:2) - repmat(c(i,1:2), N, 1)).^2, 2)) - r(i);
            dz  = max(M.obs_z(i,1) - pts(:,3), pts(:,3) - M.obs_z(i,2));
            d(:,i) = boxCombine(dxy, dz);

        case C.shape.prism
            half = M.obs_ext(i,:) / 2;
            q    = abs(pts - repmat(c(i,:), N, 1)) - repmat(half, N, 1);
            dxy  = sqrt(sum(max(q(:,1:2),0).^2, 2)) + min(max(q(:,1:2),[],2), 0);
            d(:,i) = boxCombine(dxy, q(:,3));
    end
end
end

function s = boxCombine(d_lat, d_vert)
outside = sqrt(max(d_lat,0).^2 + max(d_vert,0).^2);
inside  = min(max(d_lat, d_vert), 0);
s = outside + inside;
end
