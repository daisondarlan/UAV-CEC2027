classdef StaticCECRecordedProblem < STATICUAVCEC
% Cooperative counted evaluation and final-report ledger; NOT a sandbox.
    properties(Access=private)
        FixedBudget
        FixedDimension
        FixedID
        FixedLower
        FixedUpper
        History
        Count=0
        Reported=false
        Closed=false
        FinalDecisions
        CommonAnchor
    end
    methods
        function obj=StaticCECRecordedProblem(anchor,varargin)
            obj@STATICUAVCEC(varargin{:});
            obj.FixedBudget=obj.maxFE;
            assert(isscalar(obj.FixedBudget)&&isfinite(obj.FixedBudget)&&obj.FixedBudget>=1&&obj.FixedBudget==floor(obj.FixedBudget));
            obj.FixedDimension=obj.D; obj.FixedID=obj.instanceID;
            obj.FixedLower=obj.lower; obj.FixedUpper=obj.upper;
            assert(isnumeric(anchor)&&isreal(anchor)&&isequal(size(anchor),[1,obj.D])&&all(isfinite(anchor)));
            assert(isequal(anchor,obj.CalDec(anchor)));
            obj.CommonAnchor=anchor;
            obj.History=zeros(obj.FixedBudget,obj.D);
            obj.FinalDecisions=zeros(0,obj.D);
        end
        function X=Anchor(obj)
            % Public fixed decision vector, not fitness. Evaluating it costs 1 FE.
            X=obj.CommonAnchor;
        end
        function A=Evaluation(obj,varargin)
            obj.checkIntegrity();
            assert(~obj.Closed&&~obj.Reported,'StaticCEC:Inactive','Run already reported or closed.');
            X=varargin{1};
            assert(isnumeric(X)&&isreal(X)&&ismatrix(X)&&size(X,2)==obj.D&&all(isfinite(X),'all')&&~isempty(X), ...
                'StaticCEC:DecisionFormat','Expected nonempty finite real decision matrix.');
            assert(obj.Count+size(X,1)<=obj.FixedBudget,'StaticCEC:Budget','Budget exceeded.');
            A=Evaluation@STATICUAVCEC(obj,varargin{:});
            n=length(A); assert(n==size(X,1)&&obj.FE==obj.Count+n);
            obj.History(obj.Count+(1:n),:)=A.decs;
            obj.Count=obj.Count+n;
            obj.checkIntegrity();
        end
        function Report(obj,X)
            obj.checkIntegrity();
            assert(~obj.Closed&&~obj.Reported,'StaticCEC:DuplicateReport','Report already made.');
            assert(obj.Count==obj.FixedBudget,'StaticCEC:ReportTime','Report only at exact final budget.');
            assert(isnumeric(X)&&isreal(X)&&ismatrix(X)&&size(X,2)==obj.D&&all(isfinite(X),'all'), ...
                'StaticCEC:ReportFormat','Expected finite decision matrix; empty is zeros(0,D).');
            assert(size(X,1)<=96,'StaticCEC:ReportCap','At most 96 distinct decisions.');
            assert(size(unique(X,'rows'),1)==size(X,1),'StaticCEC:DuplicateDecision','Duplicate report row.');
            assert(all(ismember(X,obj.History,'rows')),'StaticCEC:Unevaluated','Every report row must be previously evaluated exactly.');
            obj.FinalDecisions=X; obj.Reported=true;
        end
        function S=FinalizeReports(obj)
            obj.checkIntegrity();
            assert(~obj.Closed&&obj.Count==obj.FixedBudget&&obj.Reported, ...
                'StaticCEC:Incomplete','Exact budget and explicit final report required.');
            obj.Closed=true;
            S=struct('schema','STATICUAV_CEC_REPORT_V1','instanceID',obj.FixedID,'budget',obj.FixedBudget, ...
                'optimizationFE',obj.Count,'decisions',obj.FinalDecisions,'evaluatedDecisions',obj.History);
        end
    end
    methods(Access=private)
        function checkIntegrity(obj)
            assert(obj.FE==obj.Count&&obj.maxFE==obj.FixedBudget&&obj.D==obj.FixedDimension&& ...
                obj.instanceID==obj.FixedID&&isequal(obj.lower,obj.FixedLower)&&isequal(obj.upper,obj.FixedUpper)&& ...
                isinf(obj.maxRuntime), 'StaticCEC:Integrity','Budget, clock, bounds or runtime modified.');
        end
    end
end
