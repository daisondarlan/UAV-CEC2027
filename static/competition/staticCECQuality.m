function Q=staticCECQuality(F,C,R)
% Only feasible, distinct ND objective pairs contribute. Zero for no feasible.
assert(size(F,2)==2&&size(C,2)==5&&size(F,1)==size(C,1)&&all(isfinite([F,C]),'all'));
good=all(C<=0,2); A=sortrows(F(good,:),[1,2]); keep=false(size(A,1),1); best=Inf;
for j=1:size(A,1)
    if A(j,2)<best, keep(j)=true; best=A(j,2); end
end
A=A(keep,:);
Z=(A-R.ideal)./R.scale; ref=(R.objectives-R.ideal)./R.scale;
Q=struct('score',0,'tightHVScore',0,'boundedIGDPlusScore',0,'reportedCount',size(F,1), ...
    'feasibleCount',nnz(good),'nondominatedCount',size(A,1));
if isempty(A), return; end
Q.score=staticCECHV2(Z,R.inclusiveRef)/R.inclusiveHV;
Q.tightHVScore=staticCECHV2(Z,R.tightRef)/R.tightHV;
d=zeros(size(ref,1),1);
for j=1:size(ref,1)
    d(j)=min(vecnorm(max(Z-ref(j,:),0),2,2));
end
Q.boundedIGDPlusScore=1/(1+mean(d));
assert(all(isfinite([Q.score,Q.tightHVScore,Q.boundedIGDPlusScore]))&&Q.score>=0&&Q.tightHVScore>=0);
end
