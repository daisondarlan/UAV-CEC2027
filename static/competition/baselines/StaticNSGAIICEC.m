classdef StaticNSGAIICEC < ALGORITHM
% <multi> <real> <constrained>
% Example algorithm for Track A: constrained NSGA-II that respects the
% 10,000-FE budget and reports its final population at the end.
    methods
        function main(Algorithm,Problem)
            assert(isa(Problem,'StaticCECRecordedProblem'));
            N=Problem.N; budget=Problem.maxFE;
            assert(N>=2&&N<=min(96,budget)&&N==floor(N)&&Problem.FE==0);
            X=Problem.lower+rand(N,Problem.D).*(Problem.upper-Problem.lower);
            X(1,:)=Problem.Anchor();
            pop=Problem.Evaluation(X);
            [pop,front,crowd]=Algorithm.select(pop,N);
            while true
                % PlatEMO NotTerminated can throw its termination exception,
                % so explicitly report before final invocation.
                if Problem.FE==budget
                    Problem.Report(unique(pop.decs,'rows','stable'));
                    Algorithm.NotTerminated(pop);
                    return
                end
                if ~Algorithm.NotTerminated(pop), return; end
                count=min(N,budget-Problem.FE);
                pool=TournamentSelection(2,2*ceil(count/2),front,-crowd);
                parents=pop(pool); X=OperatorGA(Problem,parents.decs);
                assert(isnumeric(X)&&size(X,1)>=count);
                offspring=Problem.Evaluation(X(1:count,:));
                [pop,front,crowd]=Algorithm.select([pop,offspring],N);
            end
        end
    end
    methods(Static,Access=private)
        function [pop,front,crowd]=select(pop,N)
            [front,level]=NDSort(pop.objs,pop.cons,N);
            next=front<level; crowd=CrowdingDistance(pop.objs,front);
            last=find(front==level); [~,order]=sort(crowd(last),'descend');
            next(last(order(1:N-sum(next))))=true;
            pop=pop(next); front=front(next); crowd=crowd(next);
        end
    end
end
