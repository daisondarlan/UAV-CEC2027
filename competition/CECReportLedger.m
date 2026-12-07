classdef CECReportLedger < handle
% Organizer-side bookkeeping only. No objective or constraint queries.
% FE is the number of completed counted evaluations (not candidate index).
    properties(SetAccess=private)
        Count=0
        Stopped=false
        Closed=false
    end
    properties(Access=private)
        Budget
        D
        Lower
        Upper
        Cap
        Evaluated
        TargetFE
        AbsoluteState
        Fraction
        SourceFE
        Decisions
        Status
        Next=1
        LastFE=NaN
        LastX
    end
    methods
        function obj=CECReportLedger(B,budget,startState,nStates,lower,upper,cap)
            assert(isscalar(B)&&B>0&&mod(B,4)==0);
            assert(isscalar(budget)&&budget==floor(budget)&&budget>0);
            assert(startState>=0&&startState==floor(startState)&&nStates>=1&&nStates==floor(nStates));
            assert((startState+nStates)*B<=budget);
            assert(isrow(lower)&&isequal(size(lower),size(upper))&&all(isfinite([lower,upper]))&&all(lower<=upper));
            assert(isscalar(cap)&&cap>=1&&cap==floor(cap));
            obj.Budget=budget; obj.D=numel(lower);
            obj.Lower=lower; obj.Upper=upper; obj.Cap=cap;
            obj.Evaluated=zeros(budget,obj.D);
            obj.LastX=zeros(0,obj.D);
            obj.AbsoluteState=repelem((startState:startState+nStates-1)',5);
            obj.Fraction=repmat([0;.25;.5;.75;1],nStates,1);
            obj.TargetFE=B*(obj.AbsoluteState+obj.Fraction);
            K=numel(obj.TargetFE);
            obj.SourceFE=nan(K,1);
            obj.Decisions=repmat({zeros(0,obj.D)},K,1);
            obj.Status=repmat({'PENDING'},K,1);
        end
        function RecordEvaluated(obj,startFE,X)
            assert(~obj.Closed&&~obj.Stopped,'CEC:Inactive','Run not active.');
            assert(startFE==obj.Count,'CEC:LedgerFE','Noncontiguous FE ledger.');
            obj.validateX(X);
            n=size(X,1);
            assert(obj.Count+n<=obj.Budget,'CEC:LedgerBudget','Ledger budget exceeded.');
            obj.Evaluated(obj.Count+(1:n),:)=X;
            obj.Count=obj.Count+n;
        end
        function Report(obj,fe,X)
            assert(~obj.Closed&&~obj.Stopped,'CEC:Inactive','Run not active.');
            assert(fe==obj.Count,'CEC:ReportFE','Report must use current completed FE.');
            obj.validateX(X);
            assert(size(X,1)<=obj.Cap,'CEC:ReportCap','Too many reported decisions.');
            assert(size(unique(X,'rows'),1)==size(X,1),'CEC:ReportDuplicate','Duplicate decision rows.');
            if ~isempty(X)
                assert(all(ismember(X,obj.Evaluated(1:obj.Count,:),'rows')), ...
                    'CEC:Provenance','Reported decision was not evaluated in this run.');
            end
            % Only strictly earlier checkpoints are irreversible. A later
            % report at this exact FE replaces the previous same-FE report.
            obj.fillBefore(fe,false);
            obj.LastFE=fe; obj.LastX=X;
        end
        function DeclareStop(obj,fe)
            assert(~obj.Closed&&~obj.Stopped,'CEC:Inactive','Run not active.');
            assert(fe==obj.Count,'CEC:ReportFE','Stop FE must match ledger.');
            obj.Stopped=true;
        end
        function S=Finalize(obj,fe)
            assert(~obj.Closed,'CEC:Inactive','Already finalized.');
            assert(fe==obj.Count,'CEC:LedgerFE','Final FE mismatch.');
            assert(fe==obj.Budget||obj.Stopped,'CEC:Incomplete','Incomplete run without declared stop.');
            obj.fillBefore(fe,true);
            while obj.Next<=numel(obj.TargetFE)
                obj.Status{obj.Next}='AFTER_STOP';
                obj.Next=obj.Next+1;
            end
            obj.Closed=true;
            S=struct();
            S.schema='DYNUAV_CEC_CHECKPOINTS_V1';
            S.targetFE=obj.TargetFE;
            S.absoluteState=obj.AbsoluteState;
            S.physicalState=mod(obj.AbsoluteState,12);
            S.fraction=obj.Fraction;
            S.sourceFE=obj.SourceFE;
            S.decisions=obj.Decisions;
            S.status=obj.Status;
            S.finalFE=fe;
            S.budget=obj.Budget;
            S.declaredStop=obj.Stopped;
        end
    end
    methods(Access=private)
        function validateX(obj,X)
            assert(isnumeric(X)&&isreal(X)&&ismatrix(X)&&size(X,2)==obj.D&&all(isfinite(X),'all'), ...
                'CEC:DecisionFormat','Expected finite real decision matrix.');
            assert(all(X>=obj.Lower & X<=obj.Upper,'all'),'CEC:DecisionBounds','Decision out of bounds.');
        end
        function fillBefore(obj,fe,inclusive)
            while obj.Next<=numel(obj.TargetFE)
                k=obj.Next;
                target=obj.TargetFE(k);
                if target>fe || (~inclusive&&target==fe), break; end
                if isnan(obj.LastFE)
                    obj.Status{k}='NO_REPORT';
                else
                    assert(obj.LastFE<=target,'CEC:FutureReport','Future report used.');
                    obj.SourceFE(k)=obj.LastFE;
                    obj.Decisions{k}=obj.LastX;
                    if isempty(obj.LastX)
                        obj.Status{k}='EMPTY_REPORT';
                    else
                        obj.Status{k}='REPORTED';
                    end
                end
                obj.Next=k+1;
            end
        end
    end
end
