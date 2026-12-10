classdef UAVStatic < STATICUAVCEC
% <2027> <multi> <real> <constrained>
% UAV path planning, Track A (static) of the proposed IEEE CEC 2027 competition
% instance --- 1 --- Map ID (1-14)
% anchor   --- 1 --- Insert the anchor into the initial population (1 yes, 0 no)
%
% This class makes the 14 static maps selectable in the PlatEMO GUI, so
% that they can be explored with PlatEMO's own algorithms. It uses the
% competition problem definition (STATICUAVCEC) unchanged. As in the
% competition, maxFE is fixed at 10,000; any other value entered for maxFE
% is replaced. Two things differ from official runs: the last generation
% may go past 10,000 evaluations, and no report is collected. GUI results
% are therefore not competition scores; use staticCECRun and
% staticCECScore for those.
%
% Uniformly sampled flight paths are rarely feasible, so by default the
% first individual of the initial population is the anchor (the common
% feasible starting solution). The empirical reference front of the map is
% shown as black dots in the objective-space plot.
%
% HV is computed with the Track A score formula: the hypervolume of the
% feasible nondominated solutions divided by that of the empirical
% reference front, after the competition normalization and with the
% reference point that includes the anchor. (PlatEMO's own HV places its
% reference point at 1.1 times the worst values on the reference front,
% which can exclude every solution that is still far from the front.)
% IGD and IGDp are computed between the feasible solutions and the
% empirical reference front after the same normalization; NaN means that
% no feasible solution was found.
%
% Run setupUAVCEC('/path/to/PlatEMO') before platemo() in each session.

    properties(SetAccess=private)
        useAnchor = true
        anchorDecision
        reference
    end
    methods
        function Setting(obj)
            [id,flag]=obj.ParameterSet(1,1);
            obj.parameter={id};                 % STATICUAVCEC reads only the map ID
            Setting@STATICUAVCEC(obj);
            if obj.maxFE~=10000
                UAVStatic.note('UAVStatic: maxFE is fixed at 10,000, as in the competition. The maxFE value entered is replaced.');
            end
            obj.maxFE=10000;
            obj.useAnchor=logical(flag);
            file=fullfile(fileparts(fileparts(which('STATICUAVCEC'))),'competition','reference','static_reference_v1.mat');
            B=load(file,'schema','references');
            assert(strcmp(B.schema,'STATICUAV_CEC_REFERENCE_V1'),'UAVStatic:Reference','Unexpected reference file.');
            R=B.references{obj.instanceID};
            assert(R.instanceID==obj.instanceID&&R.D==obj.D,'UAVStatic:Reference','Reference does not match the map.');
            obj.anchorDecision=reshape(R.anchor,1,[]);
            obj.reference=R;
        end
        function Population=Initialization(obj,N)
            if nargin<2, N=obj.N; end
            X=obj.lower+rand(N,obj.D).*(obj.upper-obj.lower);
            if obj.useAnchor, X(1,:)=obj.anchorDecision; end
            Population=obj.Evaluation(X);
        end
        function Population=Evaluation(obj,varargin)
            % Same evaluation as STATICUAVCEC, without the exact-budget check,
            % so that PlatEMO algorithms may end their last generation as usual.
            X=obj.CalDec(varargin{1});
            [F,C]=obj.EvaluateBatch(X,obj.constraintSamples);
            Population=SOLUTION(X,F,C,varargin{2:end});
            obj.FE=obj.FE+length(Population);
        end
        function R=GetOptimum(obj,~)
            % Empirical reference front (not the true Pareto front).
            R=obj.reference.objectives;
        end
        function score=CalMetric(obj,metName,Population)
            if isa(metName,'function_handle'), name=func2str(metName); else, name=char(metName); end
            if strcmpi(name,'HV')
                if isempty(Population), score=0; return; end
                Q=staticCECQuality(Population.objs,Population.cons,obj.reference);
                score=Q.score;
            elseif any(strcmpi(name,{'IGD','IGDp'}))
                if isempty(Population), score=NaN; return; end
                F=Population.objs;
                F=F(all(Population.cons<=0,2),:);
                if isempty(F), score=NaN; return; end
                lo=reshape(obj.reference.ideal,1,2); sc=reshape(obj.reference.scale,1,2);
                A=(F-lo)./sc;
                R=(obj.reference.objectives-lo)./sc;
                d=zeros(size(R,1),1);
                for j=1:size(R,1)
                    if strcmpi(name,'IGD')
                        d(j)=min(sqrt(sum((A-R(j,:)).^2,2)));
                    else
                        d(j)=min(sqrt(sum(max(A-R(j,:),0).^2,2)));
                    end
                end
                score=mean(d);
            else
                score=CalMetric@STATICUAVCEC(obj,metName,Population);
            end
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
