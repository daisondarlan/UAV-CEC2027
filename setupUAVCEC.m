function setupUAVCEC(platemoRoot)
% Set up both tracks. Use a fresh MATLAB session and pass the PlatEMO
% directory that contains platemo.m, e.g. setupUAVCEC('C:/PlatEMO/PlatEMO').
root=fileparts(mfilename('fullpath'));
setupDYNUAVCEC(platemoRoot);
addpath(fullfile(root,'static','platemo'));
addpath(genpath(fullfile(root,'static','competition')));
addpath(fullfile(root,'templates'));
assert(strcmp(which('STATICUAVCEC'),fullfile(root,'static','platemo','STATICUAVCEC.m')));
assert(strcmp(which('StaticCECRecordedProblem'),fullfile(root,'static','competition','StaticCECRecordedProblem.m')));
assert(strcmp(which('staticCECRun'),fullfile(root,'static','competition','staticCECRun.m')));
end
