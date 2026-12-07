function m=staticUAVChordMax(P,H,clearance)
% Exact (up to floating-point arithmetic) max H(x,y)+clearance-z along
% the piecewise-linear sampled route under bilinear raster interpolation.
% Each chord spans at most one grid boundary per coordinate. On each
% resulting cell interval the violation is a quadratic in chord parameter.
[nr,nc]=size(H);
assert(all(P(:,1)>=1&P(:,1)<=nc&P(:,2)>=1&P(:,2)<=nr));
A=P(1:end-1,:); D=diff(P);
assert(all(abs(D(:,1:2))<=1,'all'),'STATICUAV:ChordGrid','Use more spline samples.');
K=size(A,1); T=ones(K,2);
for j=1:2
    g=floor(min(A(:,j),A(:,j)+D(:,j)))+1;
    ok=abs(D(:,j))>eps;
    t=ones(K,1); t(ok)=(g(ok)-A(ok,j))./D(ok,j);
    ok=t>0&t<1; T(ok,j)=t(ok);
end
T=sort([zeros(K,1),T,ones(K,1)],2);
% Evaluate only nonempty cell intervals; all endpoints are included.
left=T(:,1:3); right=T(:,2:4);
[row,col]=find(right>left);
% FIND and linear indexing can retain row orientation for a 1-by-3
% interval array. Force column vectors so implicit expansion scales each
% chord row, not each spatial coordinate, even for one input chord.
row=row(:); col=col(:);
ix=sub2ind(size(left),row,col); l=left(ix); u=right(ix);
l=l(:); u=u(:);
g0=value(A(row,:)+l.*D(row,:),H,clearance);
g1=value(A(row,:)+u.*D(row,:),H,clearance);
gm=value(A(row,:)+((l+u)/2).*D(row,:),H,clearance);
a=2*(g0+g1-2*gm); b=g1-g0-a;
best=max(g0,g1); 
isConcave=a<0; v=zeros(size(a)); v(isConcave)=-b(isConcave)./(2*a(isConcave));
hit=isConcave&v>0&v<1;
best(hit)=max(best(hit),g0(hit)+b(hit).*v(hit)+a(hit).*v(hit).^2);
m=max(best);
end

function g=value(P,H,c)
[nr,nc]=size(H);
x=min(nc,max(1,P(:,1))); y=min(nr,max(1,P(:,2)));
ix=min(nc-1,floor(x)); iy=min(nr-1,floor(y));
tx=x-ix; ty=y-iy;
j=sub2ind([nr,nc],iy,ix);
v=(1-tx).*(1-ty).*H(j)+tx.*(1-ty).*H(j+nr)+ ...
    (1-tx).*ty.*H(j+1)+tx.*ty.*H(j+nr+1);
g=v+c-P(:,3);
end
