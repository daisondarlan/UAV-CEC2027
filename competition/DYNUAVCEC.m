classdef DYNUAVCEC < DYNUAV
% Prototype competition clock. Canonical DYNUAV remains unchanged.
% Fixed state budgets; split a crossing batch at the exact FE boundary.
% Not a security sandbox: official rules prohibit changing problem internals.
    methods
        function obj = DYNUAVCEC(varargin)
            obj@DYNUAV(varargin{:});
            assert(obj.D==23 && obj.M==3 && obj.envStates==12 && ...
                obj.pathSamples==101 && obj.staticConstraintSamples==1001 && ...
                obj.envelopeConstraintSamples==10001 && ismember(obj.taut,[10,25,50]), ...
                'DYNUAVCEC:Configuration','Canonical settings required.');
        end
        function b = StateBudget(obj)
            b = 96*obj.taut;
        end
        function t = EnvironmentTime(obj,fe)
            if ~isempty(obj.fixedTime)
                error('DYNUAVCEC:FixedTime','Fixed-time mode is reserved for the independent scorer.');
            end
            t = mod(floor(fe/obj.StateBudget()),obj.envStates)* ...
                (obj.data.T_horizon/obj.envStates);
        end
        function Population = Evaluation(obj,varargin)
            X = varargin{1};
            n = size(X,1);
            if n==0
                Population = SOLUTION.empty(1,0);
                return
            end
            if obj.FE+n>obj.maxFE
                error('DYNUAVCEC:Budget','Evaluation batch would exceed the declared FE budget.');
            end
            if ~isempty(obj.fixedTime)
                error('DYNUAVCEC:FixedTime','Fixed-time mode is reserved for the independent scorer.');
            end
            i=1;
            while i<=n
                count=min(n-i+1,obj.StateBudget()-mod(obj.FE,obj.StateBudget()));
                block=Evaluation@DYNUAV(obj,X(i:i+count-1,:));
                if i==1
                    Population=block;
                else
                    Population=[Population,block]; %#ok<AGROW>
                end
                i=i+count;
            end
        end
        function out=CalObj(obj,X) %#ok<INUSD,STOUT>
            error('DYNUAVCEC:CountedEvaluation','Use Evaluation to count all objective and constraint queries.');
        end
        function out=CalCon(obj,X) %#ok<INUSD,STOUT>
            error('DYNUAVCEC:CountedEvaluation','Use Evaluation to count all objective and constraint queries.');
        end
        function score=CalMetric(obj,metName,Population) %#ok<INUSD,STOUT>
            error('DYNUAVCEC:ExternalScorer','Competition scores require independent checkpoint evaluation.');
        end
    end
end
