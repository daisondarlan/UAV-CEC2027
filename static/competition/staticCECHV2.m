function hv=staticCECHV2(F,r)
% Exact dominated rectangle union, minimization, no clipping at ideal.
assert(isnumeric(F)&&isreal(F)&&size(F,2)==2&&all(isfinite(F),'all'));
assert(isnumeric(r)&&isreal(r)&&isequal(size(r),[1,2])&&all(isfinite(r)));
F=sortrows(F(all(F<r,2),:),[1,2]);
hv=0; y=r(2);
for k=1:size(F,1)
    if F(k,2)<y
        hv=hv+(r(1)-F(k,1))*(y-F(k,2)); y=F(k,2);
    end
end
assert(isfinite(hv)&&hv>=0);
end
