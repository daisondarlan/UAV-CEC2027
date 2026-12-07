function S=staticCECRun(algorithm,id,N,seed,referenceFile,referenceHash,parameters)
% Proposed official static run: 10000 FEs and explicit terminal report.
% Source review and controlled organizer execution required, not sandbox.
if nargin<7, parameters={}; end
assert(ischar(algorithm)||isstring(algorithm));
assert(isscalar(id)&&ismember(id,1:14));
assert(isscalar(N)&&isfinite(N)&&N==floor(N)&&N>=1&&N<=10000);
assert(isscalar(seed)&&isfinite(seed)&&seed>=0&&seed<=2^32-1&&seed==floor(seed));
R=staticCECLoadReference(referenceFile,referenceHash,id);
previous=rng; guard=onCleanup(@()rng(previous)); %#ok<NASGU>
rng(seed,'twister');
P=StaticCECRecordedProblem(R.anchor,'N',N,'maxFE',10000,'parameter',{id});
assert(P.D==R.D);
A=feval(char(algorithm),'save',1,'parameter',parameters,'outputFcn',@ignore);
started=tic; A.Solve(P); elapsed=toc(started);
S=P.FinalizeReports();
S.algorithm=char(algorithm); S.seed=seed; S.N_requested=N; S.N_actual=P.N;
S.referenceSHA256=referenceHash; S.wallSeconds=elapsed;
end
function ignore(~,~)
% No automatic report or metric feedback.
end
