function smoke_unified_release(platemoRoot,out)
% Package check: both tracks, both reference files, all 14 anchors and one
% full 10,000-FE static run with a known score. Called by check_installation.
root=fileparts(mfilename('fullpath'));
assert(isfolder(out));
restoredefaultpath;
addpath(root);
setupUAVCEC(platemoRoot);
smoke_release(platemoRoot);
refFile=fullfile(root,'static','competition','reference','static_reference_v1.mat');
hash='c569a37c46b4ca1bde95498cb096ac20587c233818420debf970784146080e55';
assert(strcmp(staticCECFileSHA256(refFile),hash));
W=whos('-file',refFile);
assert(isequal(sort({W.name}),sort({'schema','references','sourceSHA256','anchorSHA256'})));
B=load(refFile,'references');
expectedFields={'instanceID','D','objectives','ideal','scale','tightRef','inclusiveRef','tightHV','inclusiveHV','anchor'};
baseFields={'H','X','Y','end','n','safeH','start','theta','xmax','xmin','ymax','ymin','zmax','zmin'};
nfzFields={'nofly_c','nofly_h','nofly_r'};
dims=[27,15,27,18,15,15,15,9,15,15,24,15,15,24];
rows=struct([]);
for id=1:14
    R=B.references{id}; assert(isequal(sort(fieldnames(R)),sort(expectedFields(:))));
    assert(R.instanceID==id&&R.D==dims(id)&&size(R.objectives,2)==2);
    assert(all(isfinite(R.objectives),'all')&&all(diff(R.objectives(:,1))>0)&&all(diff(R.objectives(:,2))<0));
    P=StaticCECRecordedProblem(R.anchor,'N',1,'maxFE',1,'parameter',{id});
    assert(P.D==dims(id)&&P.M==2&&startsWith(P.instanceFile,fullfile(root,'static','upstream','problems')));
    W=whos('-file',P.instanceFile); assert(numel(W)==1&&strcmp(W.name,'terrainStruct'));
    expect=baseFields; if ismember(id,[2,4,6,7,9,10,11]), expect=[expect,nfzFields]; end
    assert(isequal(sort(fieldnames(P.data)),sort(expect(:))));
    A=P.Evaluation(P.Anchor()); assert(P.FE==1&&all(A.cons<=0,'all'));
    P.Report(A.decs); S=P.FinalizeReports(); assert(S.optimizationFE==1&&isequal(S.decisions,R.anchor));
    Q=staticCECQuality(A.objs,A.cons,R); assert(Q.score>0);
    row=struct('instanceID',id,'D',P.D,'referencePoints',size(R.objectives,1), ...
        'anchorScore',Q.score,'anchorFeasible',1,'fields',strjoin(sort(fieldnames(P.data)),';'));
    if isempty(rows), rows=row; else, rows(end+1)=row; end %#ok<AGROW>
end
assert(sum(cellfun(@(x)size(x.objectives,1),B.references))==1894);
writetable(struct2table(rows),fullfile(out,'static_staged_smoke.csv'));
% Full-budget static replay with a known result (instance 7, seed 20261205).
S=staticCECRun('StaticNSGAIICEC',7,40,20261205,refFile,hash);
Q=staticCECScore(S,refFile,hash);
assert(Q.optimizationFE==10000&&Q.feasibleCount==36&&Q.reportedCount==36);
assert(abs(Q.score-.086953802565734)<1e-10&&abs(Q.boundedIGDPlusScore-.128268337229901)<1e-10);
writetable(struct2table(Q),fullfile(out,'static_staged_run.csv'));
fprintf('PASS: 27 dynamic instances, 14 static instances, both reference files, 10000-FE static replay.\n');
end
