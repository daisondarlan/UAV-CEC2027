function Q=staticCECScore(S,referenceFile,referenceHash)
% Organizer only. Independently re-evaluate exact canonical report decisions.
assert(strcmp(S.schema,'STATICUAV_CEC_REPORT_V1')&&strcmp(S.referenceSHA256,referenceHash));
assert(S.budget==10000&&S.optimizationFE==10000);
R=staticCECLoadReference(referenceFile,referenceHash,S.instanceID);
P=STATICUAVCEC('N',1,'maxFE',10000,'parameter',{S.instanceID});
X=S.decisions; H=S.evaluatedDecisions;
assert(P.D==R.D&&isnumeric(X)&&isreal(X)&&ismatrix(X)&&size(X,2)==P.D&&size(X,1)<=96);
assert(isnumeric(H)&&isreal(H)&&isequal(size(H),[10000,P.D])&&all(isfinite([X;H]),'all'));
assert(all(H>=P.lower&H<=P.upper,'all')&&all(X>=P.lower&X<=P.upper,'all'));
assert(size(unique(X,'rows'),1)==size(X,1)&&all(ismember(X,H,'rows')));
[F,C]=P.EvaluateBatch(X,10001);
v=staticCECQuality(F,C,R);
Q=struct('schema','STATICUAV_CEC_RUN_SCORE_V1','referenceSHA256',referenceHash, ...
    'algorithm',S.algorithm,'instanceID',S.instanceID,'seed',S.seed,'optimizationFE',S.optimizationFE, ...
    'offlineScoringFE',size(X,1),'score',v.score,'tightHVScore',v.tightHVScore, ...
    'boundedIGDPlusScore',v.boundedIGDPlusScore,'reportedCount',v.reportedCount, ...
    'feasibleCount',v.feasibleCount,'nondominatedCount',v.nondominatedCount,'wallSeconds',S.wallSeconds);
end
