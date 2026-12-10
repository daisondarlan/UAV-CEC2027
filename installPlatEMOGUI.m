function installPlatEMOGUI(platemoRoot,action)
% Make the competition problems selectable in the PlatEMO GUI.
%
%   installPlatEMOGUI('/path/to/PlatEMO')            add the problems
%   installPlatEMOGUI('/path/to/PlatEMO','remove')   remove them again
%
% Pass the folder that contains platemo.m. The problems UAVStatic (Track A)
% and UAVDynamic (Track B) are copied to
%   Problems/Multi-objective optimization/UAV-CEC2027
% inside PlatEMO. They are thin subclasses of the competition problem
% definitions, so the package must be on the MATLAB path when they run:
%
%   setupUAVCEC('/path/to/PlatEMO');
%   platemo();
%
% GUI runs are for exploring the problems. They are not competition runs
% and do not give competition scores (see docs/RULES.md).
if nargin<2, action='install'; end
assert(isfile(fullfile(platemoRoot,'platemo.m')),'UAVCEC:PlatEMO','PlatEMO directory missing (expected the folder that contains platemo.m).');
target=fullfile(platemoRoot,'Problems','Multi-objective optimization','UAV-CEC2027');
root=fileparts(mfilename('fullpath'));
switch lower(char(action))
    case 'install'
        if ~isfolder(target), mkdir(target); end
        names={'UAVStatic.m','UAVDynamic.m'};
        for i=1:numel(names)
            copyfile(fullfile(root,'gui',names{i}),fullfile(target,names{i}),'f');
        end
        fprintf('Installed UAVStatic and UAVDynamic in\n  %s\n',target);
        fprintf('In each MATLAB session, run setupUAVCEC(''%s'') and then platemo().\n',platemoRoot);
    case 'remove'
        if isfolder(target)
            if any(strcmp(strsplit(path,pathsep),target)), rmpath(target); end
            rmdir(target,'s');
            fprintf('Removed %s\n',target);
        else
            fprintf('Nothing to remove: %s does not exist.\n',target);
        end
    otherwise
        error('UAVCEC:Action','Unknown action "%s". Use ''install'' or ''remove''.',char(action));
end
end
