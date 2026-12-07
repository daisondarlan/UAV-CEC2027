function S=cecRun(algorithm,terrain,severity,frequency,N,seed,parameters)
%CECRUN One proposed official competition run; no scoring feedback.
% algorithm: class name of a PlatEMO ALGORITHM with explicit Problem.Report.
% Set up benchmark and PlatEMO paths before calling. No native metric calls.
% Caller is responsible for controlled execution and source validation.
if nargin<7, parameters={}; end
assert(ischar(algorithm)||isstring(algorithm));
assert(ismember(terrain,1:3)&&ismember(severity,1:3)&&ismember(frequency,1:3));
assert(isscalar(N)&&isfinite(N)&&N>=1&&N==floor(N));
assert(isscalar(seed)&&seed>=0&&seed<=2^32-1&&seed==floor(seed));
B=[4800,2400,960]; B=B(frequency);
previous=rng; guard=onCleanup(@()rng(previous)); %#ok<NASGU>
rng(seed,'twister');
P=CECRecordedProblem(12,12,96,'N',N,'maxFE',24*B, ...
    'parameter',{terrain,severity,frequency,101,0});
A=feval(char(algorithm),'save',1,'parameter',parameters,'outputFcn',@ignore);
started=tic;
A.Solve(P);
elapsed=toc(started);
S=P.FinalizeReports();
S.algorithm=char(algorithm);
S.terrainID=terrain; S.severityID=severity; S.frequencyID=frequency;
S.N_requested=N; S.N_actual=P.N; S.seed=seed;
S.wallSeconds=elapsed;
assert(numel(S.targetFE)==60);
end

function ignore(~,~)
% No metrics, no hidden evaluations, no automatic population reporting.
end
