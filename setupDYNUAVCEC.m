function setupDYNUAVCEC(platemoRoot)
% Use a fresh MATLAB session. Pass the directory containing platemo.m.
root=fileparts(mfilename('fullpath'));
assert(isfile(fullfile(platemoRoot,'platemo.m')),'PlatEMO directory missing.');
addpath(genpath(platemoRoot));
addpath(genpath(fullfile(root,'dynuav')));
addpath(genpath(fullfile(root,'competition')));
setenv('DYNUAV_ROOT',root);
assert(strcmp(which('DYNUAV'),fullfile(root,'dynuav','platemo','DYNUAV.m')));
assert(strcmp(which('CECRecordedProblem'),fullfile(root,'competition','CECRecordedProblem.m')));
end
