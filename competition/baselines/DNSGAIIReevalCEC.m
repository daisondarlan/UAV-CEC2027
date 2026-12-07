classdef DNSGAIIReevalCEC < ALGORITHM
% <2026> <multi> <real> <constrained> <dynamic>
% Budget-aware, clock-informed NSGA-II re-evaluation baseline for DYNUAVCEC.
%
% This is NOT the paper's detector-based DNSGAIIReeval. The published
% competition clock is known; all incumbent decisions are re-evaluated at
% the next state's first opportunity. Every such evaluation consumes FE.
% Within a state, ordinary constrained NSGA-II selection and SBX/PM apply.
% No evaluated batch crosses a state boundary; no selection mixes states.
% Population size for this example is 2..96, not a restriction on entrants.
%
% PlatEMO dependency: OperatorGA with numeric decisions returns unevaluated
% decision rows (verified against d25e65d1ffba58dbf4d7e1b5259786187d12968a).
% Cite PlatEMO (Tian et al., IEEE CIM 2017) when using the platform.
% Use a noninteractive outputFcn and save=1 or inf; official scoring is external.

    methods
        function main(Algorithm,Problem)
            assert(isa(Problem,'DYNUAVCEC'),'DNSGAIIReevalCEC:Problem','Requires DYNUAVCEC.');
            B=Problem.StateBudget();
            N=Problem.N;
            budget=Problem.maxFE;
            assert(isscalar(N) && isfinite(N) && N==floor(N) && N>=2 && N<=min(96,B), ...
                'DNSGAIIReevalCEC:N','Example requires an integer population size in 2..96.');
            assert(isscalar(budget) && isfinite(budget) && budget==floor(budget) && budget>=N, ...
                'DNSGAIIReevalCEC:Budget','Integer maxFE must be at least N.');
            assert(isinf(Problem.maxRuntime),'DNSGAIIReevalCEC:Runtime', ...
                'Use fixed FE budget, not PlatEMO runtime-driven maxFE.');
            assert(Problem.FE==0,'DNSGAIIReevalCEC:Start','Start with FE=0.');

            Population=Problem.Initialization(N);
            [Population,FrontNo,CrowdDis]=Algorithm.select(Population,N);
            popState=0; % absolute state (not modulo 12)
            Algorithm.report(Problem,Population);

            while Algorithm.NotTerminated(Population)
                assert(Problem.maxFE==budget,'DNSGAIIReevalCEC:BudgetChanged', ...
                    'FE budget changed during run.');
                state=floor(Problem.FE/B);
                remaining=min(budget-Problem.FE,B-mod(Problem.FE,B));
                assert(remaining>0 && remaining==floor(remaining));
                if state~=popState
                    % Preserve decisions; update all their objective/constraint values.
                    % A diagnostic run can end during the re-evaluation. Keep only
                    % the evaluated subset, never stale values from the old state.
                    assert(mod(Problem.FE,B)==0 && state==popState+1);
                    count=min(remaining,length(Population));
                    X=Population.decs;
                    if count<length(Population)
                        X=X(randperm(length(Population),count),:);
                    end
                    Population=Problem.Evaluation(X);
                    [Population,FrontNo,CrowdDis]=Algorithm.select(Population,min(N,count));
                    popState=state;
                    Algorithm.report(Problem,Population);
                    continue % report the refreshed population before generating offspring
                end

                % OperatorGA uses pairs. Generate in decision space and trim BEFORE
                % evaluation, so even a one-FE tail is legal and no FE is hidden.
                count=min(N,remaining);
                pool=TournamentSelection(2,2*ceil(count/2),FrontNo,-CrowdDis);
                parents=Population(pool);
                X=OperatorGA(Problem,parents.decs);
                assert(isnumeric(X) && size(X,1)>=count && size(X,2)==Problem.D);
                Offspring=Problem.Evaluation(X(1:count,:));
                [Population,FrontNo,CrowdDis]=Algorithm.select([Population,Offspring],N);
                Algorithm.report(Problem,Population);
            end
        end
    end

    methods(Static,Access=private)
        function report(Problem,Population)
            if isa(Problem,'CECRecordedProblem')
                Problem.Report(unique(Population.decs,'rows','stable'));
            end
        end
        function [Population,FrontNo,CrowdDis]=select(Population,N)
            % Constrained nondominated sorting and crowding, as in NSGA-II.
            N=min(N,length(Population));
            [FrontNo,MaxFNo]=NDSort(Population.objs,Population.cons,N);
            Next=FrontNo<MaxFNo;
            CrowdDis=CrowdingDistance(Population.objs,FrontNo);
            Last=find(FrontNo==MaxFNo);
            [~,rank]=sort(CrowdDis(Last),'descend');
            Next(Last(rank(1:N-sum(Next))))=true;
            Population=Population(Next);
            FrontNo=FrontNo(Next);
            CrowdDis=CrowdDis(Next);
        end
    end
end
