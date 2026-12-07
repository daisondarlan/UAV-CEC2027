function angle=staticUAVClimbBound(ctrl,subdivisions)
% Conservative absolute pitch bound for the full cubic spline derivative.
% Each knot span is a cubic Bezier curve; its derivative on each subspan
% is a quadratic Bezier with three vector controls. A common horizontal
% direction with positive projection defines a convex cone containing
% all derivative vectors. The maximum control-vector slope relative to
% that direction bounds the actual pitch throughout the subspan.
n=size(ctrl,1); m=n-3;
persistent keys banks
if isempty(keys), keys=zeros(0,2); banks={}; end
ix=find(keys(:,1)==n&keys(:,2)==subdivisions,1);
if isempty(ix)
    S=staticUAVBasis(n,3*m+1);
    W0=zeros(m*subdivisions,n); W1=W0; W2=W0;
    a=(0:subdivisions-1)'/subdivisions; b=a+1/subdivisions; mid=(a+b)/2;
    for k=1:m
        Q=S(3*k-2:3*k+1,:);
        r1=27*Q(2,:)-8*Q(1,:)-Q(4,:);
        r2=27*Q(3,:)-Q(1,:)-8*Q(4,:);
        B=[Q(1,:);(2*r1-r2)/18;(2*r2-r1)/18;Q(4,:)];
        D=3*diff(B);
        evalD=@(t) [ (1-t).^2,2*t.*(1-t),t.^2 ]*D;
        ids=(k-1)*subdivisions+(1:subdivisions);
        W0(ids,:)=evalD(a); W2(ids,:)=evalD(b);
        W1(ids,:)=2*evalD(mid)-(W0(ids,:)+W2(ids,:))/2;
    end
    banks{end+1}=[W0;W1;W2]; keys(end+1,:)=[n,subdivisions]; ix=numel(banks);
end
V=banks{ix}*ctrl;
k=m*subdivisions; A=V(1:k,:); B=V(k+1:2*k,:); C=V(2*k+1:end,:);
direction=(A(:,1:2)+B(:,1:2)+C(:,1:2))/3;
dn=vecnorm(direction,2,2);
direction=direction./max(dn,realmin);
p=[sum(A(:,1:2).*direction,2),sum(B(:,1:2).*direction,2),sum(C(:,1:2).*direction,2)];
if any(dn<=1e-10)||any(p<=1e-10,'all')
    angle=90; return;
end
angle=min(90,max(atan2d(abs([A(:,3),B(:,3),C(:,3)]),p),[],'all')+1e-9);
end
