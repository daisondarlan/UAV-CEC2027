function check_installation(platemoRoot)
%CHECK_INSTALLATION Check that the competition package works on this machine.
%   check_installation('/path/to/PlatEMO')   % folder that contains platemo.m
%
% Loads all 41 instances and both reference files, evaluates the 14 static
% anchors, runs a short dynamic scoring check, and replays one full static
% run (instance 7, 10,000 FEs) whose score is known. Takes a few minutes.
% Use a fresh MATLAB session started in this folder.
out=tempname; mkdir(out);
smoke_unified_release(platemoRoot,out);
fprintf('Installation OK. Check files written to %s\n',out);
end
