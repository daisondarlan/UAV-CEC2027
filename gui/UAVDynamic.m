classdef UAVDynamic < DYNUAV
% <2027> <multi> <real> <constrained> <dynamic>
% UAV path planning, Track B (dynamic, DYNUAV) of the proposed IEEE CEC 2027 competition
% terrain   --- 1 --- 1 city, 2 suburban, 3 mountain
% severity  --- 2 --- 1 low, 2 medium, 3 high
% frequency --- 2 --- 1 slow, 2 medium, 3 fast
%
% This class makes the 27 dynamic instances selectable in the PlatEMO GUI,
% so that they can be explored with PlatEMO's own algorithms, including its
% dynamic ones (for example DNSGAII). It uses the problem definition DYNUAV
% unchanged and the evaluation clock of the competition: the state changes
% after every B = 4,800, 2,400 or 960 evaluations (slow, medium or fast
% changes), independent of the population size, and a run covers two
% cycles of the 12 states. The budget is therefore fixed by the instance,
% maxFE = 24B = 115,200, 57,600 or 23,040; any other value entered for
% maxFE is replaced.
%
% HV, IGD and IGDp are computed per state against the empirical reference
% front of that state, after the competition normalization, using only
% feasible solutions, and then averaged over the states visited. HV uses
% the normalized reference point (1.1, 1.1, 1.1), so it is zero until
% solutions come close to the front; IGDp is the basis of the competition
% score. A state without a feasible solution contributes zero HV and is
% left out of IGD and IGDp (the competition scores such a checkpoint as
% zero); NaN means that no state had a feasible solution.
%
% Official runs also collect reports and score 60 checkpoints. GUI results
% are therefore not competition scores; use cecRun and cecScore for those.
%
% Run setupUAVCEC('/path/to/PlatEMO') before platemo() in each session.

    properties(SetAccess=private)
        budgetPerState
        terrainID
        severityID
        stateFronts
        stateIdeal
        stateScale
    end
    methods
        function Setting(obj)
            [t,s,f]=obj.ParameterSet(1,2,2);
            assert(all(cellfun(@(v)isscalar(v)&&ismember(v,1:3),{t,s,f})),'UAVDynamic:Parameter', ...
                'terrain, severity and frequency must each be 1, 2 or 3.');
            obj.parameter={t,s,f};                    % canonical sampling and control points
            Setting@DYNUAV(obj);
            obj.terrainID=t;
            obj.severityID=s;
            assert(ismember(obj.taut,[10,25,50])&&obj.envStates==12,'UAVDynamic:Configuration','Unexpected instance settings.');
            obj.budgetPerState=96*obj.taut;                % B = 4800, 2400 or 960
            budget=24*obj.budgetPerState;
            if obj.maxFE~=budget
                UAVDynamic.note(['UAVDynamic: maxFE is fixed by the change frequency, as in the competition ' ...
                    '(115,200 / 57,600 / 23,040 for slow / medium / fast changes). The maxFE value entered is replaced.']);
            end
            obj.maxFE=budget;
            file=fullfile(fileparts(which('cecScore')),'reference','cec_reference_v1.mat');
            D=load(file,'pack'); P=D.pack;
            assert(strcmp(P.schema,'DYNUAV_CEC_OBJECTIVE_REFERENCE_V1'),'UAVDynamic:Reference','Unexpected reference file.');
            obj.stateFronts=reshape(P.fronts(obj.terrainID,obj.severityID,:),1,12);
            obj.stateIdeal=reshape(P.ideal(obj.terrainID,obj.severityID,:,:),12,3);
            obj.stateScale=reshape(P.scale(obj.terrainID,obj.severityID,:,:),12,3);
        end
        function b=StateBudget(obj)
            b=obj.budgetPerState;
        end
        function t=EnvironmentTime(obj,fe)
            if ~isempty(obj.fixedTime)
                t=EnvironmentTime@DYNUAV(obj,fe);
                return;
            end
            t=mod(floor(fe/obj.budgetPerState),obj.envStates)*(obj.data.T_horizon/obj.envStates);
        end
        function Population=Evaluation(obj,varargin)
            % Split a batch at state boundaries, as the competition clock does.
            X=varargin{1};
            n=size(X,1);
            if n==0
                Population=SOLUTION.empty(1,0);
                return
            end
            i=1;
            while i<=n
                count=min(n-i+1,obj.budgetPerState-mod(obj.FE,obj.budgetPerState));
                block=Evaluation@DYNUAV(obj,X(i:i+count-1,:));
                if i==1
                    Population=block;
                else
                    Population=[Population,block]; %#ok<AGROW>
                end
                i=i+count;
            end
        end
        function score=CalMetric(obj,metName,Population)
            if isa(metName,'function_handle'), name=func2str(metName); else, name=char(metName); end
            name=lower(name);
            if ~ismember(name,{'hv','igd','igdp'})
                score=CalMetric@DYNUAV(obj,metName,Population);
                return;
            end
            if isempty(Population), score=NaN; return; end
            adds=Population.adds(zeros(length(Population),1));
            a=floor(adds(:,1)/obj.budgetPerState);              % absolute state of each evaluation
            cuts=[0;find(a(1:end-1)~=a(2:end));length(a)];
            v=nan(1,numel(cuts)-1);
            for i=1:numel(v)
                sub=Population(cuts(i)+1:cuts(i+1));
                p=mod(a(cuts(i)+1),obj.envStates)+1;           % physical state 1..12
                F=sub.objs;
                F=F(all(sub.cons<=0,2),:);
                if isempty(F)
                    if strcmp(name,'hv'), v(i)=0; end
                    continue;
                end
                I=dynuavIndicators(F,obj.stateFronts{p},'Ideal',obj.stateIdeal(p,:),'Scale',obj.stateScale(p,:));
                switch name
                    case 'hv',  v(i)=I.HV;
                    case 'igd', v(i)=I.IGD;
                    otherwise,  v(i)=I.IGDplus;
                end
            end
            good=v(~isnan(v));
            if isempty(good), score=NaN; else, score=mean(good); end
        end
    end
    methods(Static,Access=private)
        function note(msg)
            persistent shown
            if isempty(shown)
                fprintf('%s\n',msg);
                shown=true;
            end
        end
    end
end
