# Example algorithms

The package contains one example algorithm per track. They show how to use the counted evaluation and reporting interface. They are not recommended methods and are not tuned.

## Track A: `StaticNSGAIICEC` (in `static/competition/baselines/`)

Constrained NSGA-II (nondominated sorting, crowding distance, binary tournament, SBX and polynomial mutation through PlatEMO's `OperatorGA`). The initial population is uniform random, with the common anchor in the first row. Each generation evaluates at most the remaining budget, and the final population is reported when the budget of 10,000 FEs is used. Population size 2 to 96.

## Track B: `DNSGAIIReevalCEC` (in this folder)

Constrained NSGA-II that knows the evaluation clock. At the first evaluation of each new state it re-evaluates its population (this costs FEs), then continues NSGA-II within the state. No evaluation batch crosses a state boundary. It reports its population after initialization, after each re-evaluation and after each generation. Population size 2 to 96.

Run them with `staticCECRun` and `cecRun`; see the README. The templates in `templates/` are copies of these two classes with comments that mark the parts to replace.
