function S = dynuavIndicators(approxObj,referenceObj,varargin)
%DYNUAVINDICATORS Normalized HV, IGD, and IGD+ for DYNUAV.
%
% S = dynuavIndicators(APPROX,REFERENCE) normalizes every objective using
% the state-specific empirical REFERENCE front and evaluates all three
% indicators in the same normalized space. Objectives are minimized.
%
% Final-study analysis should pass the frozen metric-normalization bounds via
% 'Ideal' and 'Scale'. If omitted, the function retains its historical
% diagnostic behavior and derives min/max scaling from REFERENCE.
%
% The default normalized HV reference point is [1.1 1.1 1.1]. Hypervolume
% is calculated exactly for the three-objective DYNUAV setting rather than
% through PlatEMO's generic HV wrapper (which applies its own normalization).

ip = inputParser;
ip.addParameter('HVReference',[1.1 1.1 1.1],@(x)isnumeric(x)&&numel(x)==3);
ip.addParameter('Ideal',[],@(x)isempty(x)||(isnumeric(x)&&numel(x)==3));
ip.addParameter('Scale',[],@(x)isempty(x)||(isnumeric(x)&&numel(x)==3));
ip.parse(varargin{:});
hvRef = reshape(ip.Results.HVReference,1,[]);
idealIn = ip.Results.Ideal;
scaleIn = ip.Results.Scale;
if xor(isempty(idealIn),isempty(scaleIn))
    error('dynuavIndicators:Normalization', ...
        'Ideal and Scale must either both be supplied or both be omitted.');
end

A = double(approxObj);
R = double(referenceObj);
if size(R,2) ~= 3 || (~isempty(A) && size(A,2) ~= 3)
    error('dynuavIndicators:Dimension','DYNUAV indicators require three objectives.');
end
R = R(all(isfinite(R),2),:);
A = A(all(isfinite(A),2),:);
if isempty(R)
    error('dynuavIndicators:Reference','Reference front is empty.');
end

if isempty(idealIn)
    lo = min(R,[],1);
    hi = max(R,[],1);
    span = hi-lo;
    span(span<=eps(max(abs([lo;hi]),[],1))) = 1;
    normalizationSource = 'REFERENCE_DERIVED_DIAGNOSTIC';
else
    lo = reshape(double(idealIn),1,3);
    span = reshape(double(scaleIn),1,3);
    if any(~isfinite(lo)) || any(~isfinite(span)) || any(span<=0)
        error('dynuavIndicators:Normalization', ...
            'Supplied Ideal/Scale must be finite and Scale must be >0.');
    end
    hi = lo+span;
    normalizationSource = 'EXPLICIT_FROZEN_METRIC_NORMALIZATION';
end
Rn = (R-lo)./span;
An = (A-lo)./span;

S = struct();
S.ideal = lo;
S.nadir = hi;
S.span = span;
S.hvReference = hvRef;
S.normalizationSource = normalizationSource;
S.nApprox = size(A,1);
S.nReference = size(R,1);

if isempty(An)
    S.HV = 0;
    S.IGD = inf;
    S.IGDplus = inf;
    return;
end

% Distance from each reference point to its nearest approximation point.
% Block the calculation to keep memory bounded for dense empirical references
% (some final DYNUAV state fronts contain >10k points) while still using
% vectorized BLAS/implicit-expansion operations.
[d2,d2p] = nearestDistances(Rn,An);
S.IGD = mean(d2);
S.IGDplus = mean(d2p);

% HV only receives points that dominate at least some volume bounded by the
% fixed normalized reference point. Retain any better-than-zero coordinates;
% a final pooled reference set should normally keep all relevant values in
% [0,1], but negative normalized values are mathematically valid if present.
H = An(all(An < hvRef,2),:);
if isempty(H)
    S.HV = 0;
else
    % Remove dominated/duplicate points in objective space.
    keep = true(size(H,1),1);
    for i = 1:size(H,1)
        if ~keep(i), continue; end
        for j = 1:size(H,1)
            if i==j, continue; end
            if all(H(j,:)<=H(i,:)) && any(H(j,:)<H(i,:))
                keep(i) = false;
                break;
            end
        end
    end
    H = unique(H(keep,:),'rows','stable');
    S.HV = exactHV3(H,hvRef);
end
end

function [d,dplus] = nearestDistances(R,A)
nR = size(R,1);
d = zeros(nR,1);
dplus = zeros(nR,1);
block = 2048;
a2 = sum(A.^2,2)';
for i0 = 1:block:nR
    ii = i0:min(i0+block-1,nR);
    B = R(ii,:);
    b2 = sum(B.^2,2);
    D2 = max(b2 + a2 - 2*(B*A'),0);
    d(ii) = sqrt(min(D2,[],2));

    % IGD+ for minimization: only approximation-side worsening contributes.
    delta = reshape(A,1,size(A,1),3) - reshape(B,size(B,1),1,3);
    Dp2 = sum(max(delta,0).^2,3);
    dplus(ii) = sqrt(min(Dp2,[],2));
end
end

function v = exactHV3(P,r)
% Exact dominated hypervolume in 3D for minimization.
x = unique(P(:,1));
x = sort(x(x<r(1)));
if isempty(x), v = 0; return; end
breaks = [x; r(1)];
v = 0;
for i = 1:numel(x)
    active = P(P(:,1)<=x(i),2:3);
    dx = breaks(i+1)-breaks(i);
    if dx>0
        v = v + dx*area2D(active,r(2:3));
    end
end
end

function a = area2D(P,r)
% Exact union area of minimization rectangles [y,r_y] x [z,r_z].
P = P(P(:,1)<r(1) & P(:,2)<r(2),:);
if isempty(P), a = 0; return; end
y = unique(P(:,1));
y = sort(y);
breaks = [y; r(1)];
a = 0;
for i = 1:numel(y)
    active = P(P(:,1)<=y(i),2);
    if isempty(active), continue; end
    z = min(active);
    dy = breaks(i+1)-breaks(i);
    if dy>0 && z<r(2)
        a = a + dy*(r(2)-z);
    end
end
end
