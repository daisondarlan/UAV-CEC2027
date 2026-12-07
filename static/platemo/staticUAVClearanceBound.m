function [upper,chordMax,errorBound,errXYZ]=staticUAVClearanceBound(P,ctrl,H,clearance,gradient)
% Upper bound on continuous cubic spline clearance violation for a bilinear
% raster. Exact maximum along each chord, plus a conservative spline-to-
% chord interpolation error via the second derivative control polygon.
% Assumes open-uniform cubic basis, uniform parameter samples including ends.
n=size(ctrl,1); K=size(P,1); p=3; q=n-p-1;
assert(n>=4&&K>=2&&size(P,2)==3&&size(ctrl,2)==3);
U=[zeros(1,p+1),(1:q)/(q+1),ones(1,p+1)];
i=1:n-1;
D=p*diff(ctrl)./(U(i+p+1)-U(i+1))';
V=U(2:end-1); i=1:n-2;
DD=(p-1)*diff(D)./(V(i+p)-V(i+1))';
errXYZ=max(abs(DD),[],1)/(8*(K-1)^2);
% Error for a Lipschitz bilinear raster, with per-axis slope bounds.
errorBound=sum(gradient.*errXYZ(1:2))+errXYZ(3);
chordMax=staticUAVChordMax(P,H,clearance);
% Tiny numerical cushion, distinct from the physical clearance requirement.
upper=chordMax+errorBound+1e-9;
end
