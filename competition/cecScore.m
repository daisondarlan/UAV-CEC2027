function [summary,T]=cecScore(S,referenceFile)
% Organizer-side scoring of a trusted, finalized official cecRun bundle.
% Never pass this result to an optimizer during a run.
if nargin<2||isempty(referenceFile)
    referenceFile=fullfile(fileparts(mfilename('fullpath')),'reference','cec_reference_v1.mat');
end
assert(strcmp(S.schema,'DYNUAV_CEC_CHECKPOINTS_V1'));
assert(isscalar(S.terrainID)&&ismember(S.terrainID,1:3)&&isscalar(S.severityID)&&ismember(S.severityID,1:3));
assert(isscalar(S.frequencyID)&&ismember(S.frequencyID,1:3));
B=[4800 2400 960]; B=B(S.frequencyID);
st=repelem((12:23)',5); fr=repmat([0;.25;.5;.75;1],12,1);
target=B*(st+fr);
assert(S.budget==24*B&&isequal(S.targetFE,target)&&isequal(S.absoluteState,st)&& ...
    isequal(S.physicalState,mod(st,12))&&isequal(S.fraction,fr),'CEC:Schedule','Invalid official schedule.');
assert(isscalar(S.finalFE)&&isfinite(S.finalFE)&&S.finalFE==floor(S.finalFE)&&S.finalFE>=0&&S.finalFE<=S.budget);
assert(islogical(S.declaredStop)&&isscalar(S.declaredStop)&&(S.finalFE==S.budget||S.declaredStop));
assert(iscell(S.decisions)&&isequal(size(S.decisions),[60 1])&&iscell(S.status)&&isequal(size(S.status),[60 1])&& ...
    isnumeric(S.sourceFE)&&isreal(S.sourceFE)&&isequal(size(S.sourceFE),[60 1]));
D=load(referenceFile,'pack'); Pk=D.pack;
assert(strcmp(Pk.schema,'DYNUAV_CEC_OBJECTIVE_REFERENCE_V1'));
assert(isequal(size(Pk.fronts),[3 3 12])&&isequal(size(Pk.ideal),[3 3 12 3])&&isequal(size(Pk.scale),[3 3 12 3]));
assert(all(isfinite(Pk.ideal),'all')&&all(isfinite(Pk.scale),'all')&&all(Pk.scale>0,'all'));
assert(isequal(Pk.hvReferencePoint,[1.1 1.1 1.1]));
P=DYNUAV('N',96,'maxFE',6000,'parameter',{S.terrainID,S.severityID,S.frequencyID,101,0});
% Validate all input first. Trusted ledger establishes provenance; scorer
% checks schedule and bundle consistency, cannot re-prove prior evaluations.
lastSource=-inf; lastX=zeros(0,23);
for k=1:60
    X=S.decisions{k}; sf=S.sourceFE(k); status=S.status{k};
    assert(isnumeric(X)&&isreal(X)&&ismatrix(X)&&size(X,2)==23&&size(X,1)<=96&& ...
        all(isfinite(X),'all')&&all(X>=P.lower & X<=P.upper,'all')&&size(unique(X,'rows'),1)==size(X,1), ...
        'CEC:ScoreDecision','Invalid checkpoint decisions.');
    if target(k)>S.finalFE
        assert(S.declaredStop&&strcmp(status,'AFTER_STOP')&&isempty(X)&&isnan(sf),'CEC:StopStatus','Invalid post-stop checkpoint.');
    elseif strcmp(status,'NO_REPORT')
        assert(isempty(X)&&isnan(sf)&&lastSource==-inf,'CEC:NoReport','Invalid missing-report checkpoint.');
    else
        assert((strcmp(status,'REPORTED')&&~isempty(X))||(strcmp(status,'EMPTY_REPORT')&&isempty(X)), ...
            'CEC:ReportStatus','Invalid checkpoint status.');
        assert(isfinite(sf)&&sf>=0&&sf==floor(sf)&&sf<=target(k)&&sf<=S.finalFE&&sf>=lastSource, ...
            'CEC:ScoreSource','Invalid source FE.');
        if sf==lastSource
            assert(isequal(X,lastX),'CEC:ReportMismatch','Different decisions at identical report FE.');
        end
        lastSource=sf; lastX=X;
    end
    if k>1&&target(k)==target(k-1)
        assert(isequaln(sf,S.sourceFE(k-1))&&strcmp(status,S.status{k-1})&&isequal(X,S.decisions{k-1}), ...
            'CEC:BoundaryReport','Boundary checkpoints must share one report.');
    end
end
n=zeros(60,1); nf=n; Q=n; HV=n; igdp=inf(60,1); minCV=nan(60,1);
for k=1:60
    X=S.decisions{k}; n(k)=size(X,1);
    if isempty(X), continue; end
    p=S.physicalState(k)+1;
    P.fixedTime=10*(p-1);
    A=P.Evaluation(X);
    assert(isequal(A.decs,X),'CEC:ScoreRepair','Scoring repaired a reported decision.');
    F=A.objs; C=A.cons;
    assert(all(isfinite([F,C]),'all'));
    good=all(C<=0,2); nf(k)=sum(good);
    minCV(k)=min(sum(max(C,0),2));
    if ~any(good), continue; end
    R=Pk.fronts{S.terrainID,S.severityID,p};
    lo=reshape(Pk.ideal(S.terrainID,S.severityID,p,:),1,3);
    sc=reshape(Pk.scale(S.terrainID,S.severityID,p,:),1,3);
    assert(isnumeric(R)&&isreal(R)&&size(R,2)==3&&~isempty(R)&&all(isfinite(R),'all'));
    I=dynuavIndicators(F(good,:),R,'Ideal',lo,'Scale',sc,'HVReference',Pk.hvReferencePoint);
    igdp(k)=I.IGDplus; HV(k)=I.HV; Q(k)=1/(1+igdp(k));
    assert(isfinite(Q(k))&&Q(k)>0&&Q(k)<=1);
end
assert(P.FE==sum(n),'CEC:ScorerFE','Offline scorer FE accounting mismatch.');
T=table(target,st,mod(st,12),fr,S.sourceFE,S.status,n,nf,minCV,igdp,HV,Q, ...
    'VariableNames',{'targetFE','absoluteState','physicalState','fraction','sourceFE','status','nDecisions','nFeasible','minCV','IGDplus','HV','quality'});
summary=struct('schema','DYNUAV_CEC_RUN_SCORE_V1','algorithm',S.algorithm, ...
    'terrainID',S.terrainID,'severityID',S.severityID,'frequencyID',S.frequencyID,'seed',S.seed, ...
    'optimizationFE',S.finalFE,'offlineScoringFE',P.FE,'meanQuality',mean(Q), ...
    'feasibleCheckpointRate',mean(nf>0),'CAHV',mean(HV),'endQuality',mean(Q(fr==1)), ...
    'referenceSHA256',cecFileSHA256(referenceFile));
end
