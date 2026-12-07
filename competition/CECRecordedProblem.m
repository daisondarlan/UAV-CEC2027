classdef CECRecordedProblem < DYNUAVCEC
% Counted evaluator plus reporting ledger for the dynamic track.
% This is a cooperative research interface, not a security sandbox.
% Use cecRun for official 24-state runs. Constructor permits short QA runs.
    properties(Access=private)
        Ledger
        FixedBudget
        FixedStateBudget
    end
    methods
        function obj=CECRecordedProblem(reportStart,reportCount,cap,varargin)
            obj@DYNUAVCEC(varargin{:});
            obj.FixedBudget=obj.maxFE;
            obj.FixedStateBudget=obj.StateBudget();
            obj.Ledger=CECReportLedger(obj.FixedStateBudget,obj.FixedBudget, ...
                reportStart,reportCount,obj.lower,obj.upper,cap);
        end
        function A=Evaluation(obj,varargin)
            obj.checkIntegrity();
            assert(~obj.Ledger.Stopped&&~obj.Ledger.Closed,'CEC:Inactive','Run not active.');
            X=varargin{1};
            assert(isnumeric(X)&&isreal(X)&&ismatrix(X)&&size(X,2)==obj.D&&all(isfinite(X),'all'), ...
                'CEC:DecisionFormat','Expected finite real decision matrix.');
            startFE=obj.FE;
            A=Evaluation@DYNUAVCEC(obj,varargin{:});
            if ~isempty(A)
                % Store actual canonical decisions after CalDec, not submitted
                % pre-repair values. A reported row must match these exactly.
                assert(obj.FE-startFE==length(A),'CEC:LedgerFE','FE mismatch.');
                obj.Ledger.RecordEvaluated(startFE,A.decs);
            end
            obj.checkIntegrity();
        end
        function Report(obj,X)
            obj.checkIntegrity();
            obj.Ledger.Report(obj.FE,X);
        end
        function DeclareStop(obj)
            obj.checkIntegrity();
            obj.Ledger.DeclareStop(obj.FE);
        end
        function S=FinalizeReports(obj)
            % Organizer only; participants must not call this method.
            obj.checkIntegrity();
            S=obj.Ledger.Finalize(obj.FE);
        end
    end
    methods(Access=private)
        function checkIntegrity(obj)
            assert(obj.maxFE==obj.FixedBudget&&obj.StateBudget()==obj.FixedStateBudget&& ...
                obj.FE==obj.Ledger.Count&&isempty(obj.fixedTime), ...
                'CEC:Integrity','Evaluation clock or budget modified.');
        end
    end
end
