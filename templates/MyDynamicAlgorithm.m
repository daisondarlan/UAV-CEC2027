classdef MyDynamicAlgorithm < ALGORITHM
% <2027> <multi> <real> <constrained> <dynamic>
% Template for a Track B (dynamic) entry. Rename the class and the file.
%
% As provided, this is the Track B example algorithm (NSGA-II that
% re-evaluates its population after each change), so it runs unchanged:
%   S = cecRun('MyDynamicAlgorithm', 2, 2, 3, 32, 20261205);
%
% What every Track B algorithm must do (see docs/RULES.md):
%   1. Evaluate solutions only with Problem.Evaluation(X) or
%      Problem.Initialization(N). Each row costs one function evaluation (FE).
%   2. The problem changes every B = Problem.StateBudget() FEs: evaluation
%      number j (counting from 0) is computed in state floor(j/B) mod 12.
%      Problem.FE tells you where you are; changes are not announced otherwise.
%   3. Use at most Problem.maxFE = 24*B FEs.
%   4. Call Problem.Report(X) after initialization and whenever your current
%      answer changes. X holds at most 96 distinct rows evaluated in this run
%      (e.g. unique(Population.decs,'rows','stable')); zeros(0,Problem.D)
%      reports an empty set. Reports cost no FE and return nothing.
%   5. If you stop before the budget, call Problem.DeclareStop() and return.
%      All checkpoints strictly after the declared termination score zero.
%   6. Do not call PlatEMO metrics, FinalizeReports, or anything that
%      computes objectives or constraints outside the counted evaluation.
% Population size, operators, change response, constraint handling and
% archives are your choice.

    methods
        function main(Algorithm,Problem)
            assert(isa(Problem,'DYNUAVCEC'),'MyDynamicAlgorithm:Problem','Requires DYNUAVCEC.');
            B=Problem.StateBudget();
            N=Problem.N;
            budget=Problem.maxFE;
            assert(isscalar(N) && isfinite(N) && N==floor(N) && N>=2 && N<=min(96,B), ...
                'MyDynamicAlgorithm:N','This template expects a population size in 2..96.');
            assert(isinf(Problem.maxRuntime),'MyDynamicAlgorithm:Runtime', ...
                'Use the fixed FE budget, not a runtime limit.');
            assert(Problem.FE==0,'MyDynamicAlgorithm:Start','Start with FE=0.');

            % ---- Initialization (replace with your own) ----------------
            Population=Problem.Initialization(N);
            [Population,FrontNo,CrowdDis]=Algorithm.select(Population,N);
            popState=0;                         % state of the stored values
            Algorithm.report(Problem,Population);

            while Algorithm.NotTerminated(Population)
                state=floor(Problem.FE/B);      % absolute state index
                remaining=min(budget-Problem.FE,B-mod(Problem.FE,B));

                if state~=popState
                    % ---- Change response (replace with your own) -------
                    % The stored objective and constraint values belong to the
                    % previous state. Here: re-evaluate the population (costs FE).
                    count=min(remaining,length(Population));
                    X=Population.decs;
                    if count<length(Population)
                        X=X(randperm(length(Population),count),:);
                    end
                    Population=Problem.Evaluation(X);
                    [Population,FrontNo,CrowdDis]=Algorithm.select(Population,min(N,count));
                    popState=state;
                    Algorithm.report(Problem,Population);
                    continue
                end

                % ---- One generation within a state (replace) ------------
                % Generate offspring, then evaluate no more than 'remaining'
                % rows so that a batch never mixes two states.
                count=min(N,remaining);
                pool=TournamentSelection(2,2*ceil(count/2),FrontNo,-CrowdDis);
                parents=Population(pool);
                X=OperatorGA(Problem,parents.decs);
                Offspring=Problem.Evaluation(X(1:count,:));
                [Population,FrontNo,CrowdDis]=Algorithm.select([Population,Offspring],N);
                Algorithm.report(Problem,Population);
            end
        end
    end

    methods(Static,Access=private)
        function report(Problem,Population)
            % Keep this: it tells the organizers your current answer.
            if isa(Problem,'CECRecordedProblem')
                Problem.Report(unique(Population.decs,'rows','stable'));
            end
        end
        function [Population,FrontNo,CrowdDis]=select(Population,N)
            % Constrained nondominated sorting and crowding distance.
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
