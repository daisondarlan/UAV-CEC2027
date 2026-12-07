classdef MyStaticAlgorithm < ALGORITHM
% <multi> <real> <constrained>
% Template for a Track A (static) entry. Rename the class and the file.
%
% As provided, this is the Track A example algorithm (constrained NSGA-II),
% so it runs unchanged:
%   S = staticCECRun('MyStaticAlgorithm', 7, 40, 20261205, ref, hash);
%
% What every Track A algorithm must do (see docs/RULES.md):
%   1. Evaluate solutions only with Problem.Evaluation(X). Each row costs one
%      function evaluation (FE), including repeats and the anchor.
%   2. Use exactly Problem.maxFE = 10,000 FEs; never exceed it.
%   3. When Problem.FE reaches 10,000, call Problem.Report(X) once, with at
%      most 96 distinct rows that were evaluated in this run (for example
%      unique(Population.decs,'rows','stable')). Then return.
%   4. Do not call PlatEMO metrics, FinalizeReports, or any other function
%      that computes objectives or constraints outside Problem.Evaluation.
% You are free to choose the population size, initialization, variation,
% constraint handling and archive. Problem.Anchor() returns a feasible
% decision vector for the instance (optional; evaluating it costs one FE).

    methods
        function main(Algorithm,Problem)
            assert(isa(Problem,'StaticCECRecordedProblem'));
            N=Problem.N; budget=Problem.maxFE;
            assert(N>=2&&N<=min(96,budget)&&N==floor(N)&&Problem.FE==0);

            % ---- Initialization (replace with your own) ----------------
            X=Problem.lower+rand(N,Problem.D).*(Problem.upper-Problem.lower);
            X(1,:)=Problem.Anchor();          % optional common feasible start
            pop=Problem.Evaluation(X);
            [pop,front,crowd]=Algorithm.select(pop,N);

            while true
                % ---- Final report: keep this block ---------------------
                % PlatEMO's NotTerminated can end the run when the budget
                % is used, so report before calling it at the last FE.
                if Problem.FE==budget
                    Problem.Report(unique(pop.decs,'rows','stable'));
                    Algorithm.NotTerminated(pop);
                    return
                end
                if ~Algorithm.NotTerminated(pop), return; end

                % ---- One generation (replace with your own) ------------
                % Never request more evaluations than remain in the budget.
                count=min(N,budget-Problem.FE);
                pool=TournamentSelection(2,2*ceil(count/2),front,-crowd);
                parents=pop(pool); X=OperatorGA(Problem,parents.decs);
                offspring=Problem.Evaluation(X(1:count,:));
                [pop,front,crowd]=Algorithm.select([pop,offspring],N);
            end
        end
    end
    methods(Static,Access=private)
        function [pop,front,crowd]=select(pop,N)
            % Constrained nondominated sorting and crowding distance.
            [front,level]=NDSort(pop.objs,pop.cons,N);
            next=front<level; crowd=CrowdingDistance(pop.objs,front);
            last=find(front==level); [~,order]=sort(crowd(last),'descend');
            next(last(order(1:N-sum(next))))=true;
            pop=pop(next); front=front(next); crowd=crowd(next);
        end
    end
end
