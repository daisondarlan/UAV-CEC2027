classdef UAVStatic < STATICUAVCEC
% <2027> <multi> <real> <constrained>
% UAV path planning, Track A (static) of the proposed IEEE CEC 2027 competition
% instance --- 1 --- Map ID (1-14)
% anchor   --- 1 --- Insert the anchor into the initial population (1 yes, 0 no)
%
% This class makes the 14 static maps selectable in the PlatEMO GUI, so
% that they can be explored with PlatEMO's own algorithms. It uses the
% competition problem definition (STATICUAVCEC) unchanged. Two things
% differ from official runs: the 10,000-evaluation budget is not enforced
% exactly, and no report is collected. GUI results are therefore not
% competition scores; use staticCECRun and staticCECScore for those.
%
% Uniformly sampled flight paths are rarely feasible, so by default the
% first individual of the initial population is the anchor (the common
% feasible starting solution). The empirical reference front of the map is
% shown as black dots in the objective-space plot.
%
% Run setupUAVCEC('/path/to/PlatEMO') before platemo() in each session.

    properties(SetAccess=private)
        useAnchor = true
        anchorDecision
        referenceFront
    end
    methods
        function Setting(obj)
            [id,flag]=obj.ParameterSet(1,1);
            obj.parameter={id};                 % STATICUAVCEC reads only the map ID
            Setting@STATICUAVCEC(obj);
            obj.useAnchor=logical(flag);
            file=fullfile(fileparts(fileparts(which('STATICUAVCEC'))),'competition','reference','static_reference_v1.mat');
            B=load(file,'schema','references');
            assert(strcmp(B.schema,'STATICUAV_CEC_REFERENCE_V1'),'UAVStatic:Reference','Unexpected reference file.');
            R=B.references{obj.instanceID};
            assert(R.instanceID==obj.instanceID&&R.D==obj.D,'UAVStatic:Reference','Reference does not match the map.');
            obj.anchorDecision=reshape(R.anchor,1,[]);
            obj.referenceFront=R.objectives;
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
            R=obj.referenceFront;
        end
    end
end
