function q=cecQuality(A,C,R,lo,scale)
%CECQUALITY Candidate bounded normalized IGD+ checkpoint score.
% A,C are independently evaluated objectives and constraints at checkpoint.
% Empty or entirely infeasible approximation => zero. Reject invalid inputs.
assert(size(A,2)==3 && size(C,2)==5 && size(A,1)==size(C,1));
assert(size(R,2)==3 && ~isempty(R));
assert(numel(lo)==3 && numel(scale)==3 && all(scale(:)>0));
assert(all(isfinite([A(:);C(:);R(:);lo(:);scale(:)])));
A=A(all(C<=0,2),:);
if isempty(A), q=0; return; end
lo=reshape(lo,1,3); scale=reshape(scale,1,3);
A=(A-lo)./scale;
R=(R-lo)./scale;
d=zeros(size(R,1),1);
for i=1:size(R,1)
    d(i)=min(sqrt(sum(max(A-R(i,:),0).^2,2)));
end
q=1/(1+mean(d));
end
