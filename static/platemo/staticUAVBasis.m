function B=staticUAVBasis(n,k)
% Cached open-uniform clamped cubic B-spline basis, no toolbox.
persistent keys values
if isempty(keys), keys=zeros(0,2); values={}; end
assert(n>=4&&n==floor(n)&&k>=2&&k==floor(k));
ix=find(keys(:,1)==n&keys(:,2)==k,1);
if ~isempty(ix), B=values{ix}; return; end
p=3; q=n-p-1;
U=[zeros(1,p+1),(1:q)/(q+1),ones(1,p+1)];
u=linspace(0,1,k)'; B=zeros(k,numel(U)-1);
for j=1:size(B,2), B(:,j)=double(u>=U(j)&u<U(j+1)); end
for d=1:p
    V=zeros(k,size(B,2)-1);
    for j=1:size(V,2)
        a=U(j+d)-U(j); b=U(j+d+1)-U(j+1);
        if a>0, V(:,j)=V(:,j)+(u-U(j))/a.*B(:,j); end
        if b>0, V(:,j)=V(:,j)+(U(j+d+1)-u)/b.*B(:,j+1); end
    end
    B=V;
end
B(end,:)=0; B(end,end)=1;
assert(size(B,2)==n&&max(abs(sum(B,2)-1))<1e-12&&all(B>=-1e-14,'all'));
keys(end+1,:)=[n,k]; values{end+1}=B;
end
