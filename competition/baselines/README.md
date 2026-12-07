# Example algorithms

The package includes one example algorithm per track to illustrate the counted evaluation and reporting interface. Neither algorithm is tuned or intended as a recommended method.

## Track A: `StaticNSGAIICEC` (in `static/competition/baselines/`)

Constrained NSGA-II (nondominated sorting, crowding distance, binary tournament, SBX and polynomial mutation through PlatEMO's `OperatorGA`). The initial population is sampled uniformly within the variable bounds, with the common feasible anchor replacing the first decision vector. Each generation respects the remaining evaluation budget, and the final population is reported after exactly 10,000 FEs. The example supports population sizes from 2 to 96.

## Track B: `DNSGAIIReevalCEC` (in this folder)

Constrained NSGA-II with population re-evaluation following environmental changes. At the beginning of each new state, the population is re-evaluated using the counted evaluation interface, after which NSGA-II continues within that state. Evaluation batches do not cross state boundaries. The population is reported after initialization, after each re-evaluation and after each generation. The example supports population sizes from 2 to 96.

Run the examples with `staticCECRun` and `cecRun`; see the [main README](../../README.md#quick-start). The [algorithm templates](../../templates/) contain the same methods with comments indicating which sections can be adapted.
