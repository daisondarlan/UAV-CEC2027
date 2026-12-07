# Multiobjective Optimization for UAV Path Planning: Static and Dynamic Challenges

Competition package for the proposed IEEE CEC 2027 competition. Website, with an interactive 3-D view of every instance: <https://daisondarlan.github.io/UAV-CEC2027/>

Every candidate solution is a three-dimensional route for an unmanned aerial vehicle (UAV) flying over 3-D terrain, buildings and restricted airspace, encoded as a real-valued vector of spline control points. The problems are constrained multiobjective problems with a fixed budget of function evaluations (FEs); no knowledge of UAVs is needed.

- **Track A (static):** 14 terrain maps, 9 to 27 variables, 2 objectives (route length, mean altitude), 5 constraints, 10,000 FEs per run.
- **Track B (dynamic):** 27 instances in which air traffic, weather and restricted areas change the problem every B evaluations; 23 variables, 3 objectives (adds flight risk), 5 constraints, 24B FEs per run.

The two tracks are ranked separately. The full rules are in [docs/RULES.md](docs/RULES.md).

> This is a proposed competition. Rules and dates may change until it is accepted and launched.

## Requirements

- MATLAB (tested with R2023a).
- [PlatEMO](https://github.com/BIMK/PlatEMO), installed separately. The package was tested with PlatEMO commit `d25e65d1ffba58dbf4d7e1b5259786187d12968a`; official runs use that version.
- Python 3 (standard library only) is needed only for the ranking scripts in `organizer/`.

## Quick start

Start a fresh MATLAB session in this folder.

```matlab
setupUAVCEC('/path/to/PlatEMO')        % folder that contains platemo.m
check_installation('/path/to/PlatEMO') % optional, a few minutes
```

Run and score the example algorithm on one instance of each track:

```matlab
% Track A: instance 7, population 40, 10,000 FEs (about 20 s on one core)
ref  = fullfile(pwd,'static','competition','reference','static_reference_v1.mat');
hash = 'c569a37c46b4ca1bde95498cb096ac20587c233818420debf970784146080e55';
S = staticCECRun('StaticNSGAIICEC', 7, 40, 20261205, ref, hash);
Q = staticCECScore(S, ref, hash);   % Q.score is the run score

% Track B: suburban terrain, medium severity, fast changes (23,040 FEs, about 3 min)
S = cecRun('DNSGAIIReevalCEC', 2, 2, 3, 32, 20261205);
[Q, T] = cecScore(S);               % Q.meanQuality is the run score; T has the 60 checkpoints
```

The arguments are `staticCECRun(algorithm, instance, populationSize, seed, referenceFile, referenceHash)` and `cecRun(algorithm, terrain, severity, frequency, populationSize, seed)`. The scorers re-evaluate the reported solutions after the run, as the organizers will.

## Writing your algorithm

Your entry is a PlatEMO `ALGORITHM` class. Start from a template:

- [`templates/MyStaticAlgorithm.m`](templates/MyStaticAlgorithm.m) for Track A
- [`templates/MyDynamicAlgorithm.m`](templates/MyDynamicAlgorithm.m) for Track B

Both run unchanged (they are copies of the example algorithms) and list, at the top, the few things every entry must do. In short:

| | Track A | Track B |
|---|---|---|
| Evaluate | `Problem.Evaluation(X)`; one FE per row | `Problem.Evaluation(X)` or `Problem.Initialization(N)`; one FE per row |
| Budget | exactly `Problem.maxFE` = 10,000 | at most `Problem.maxFE` = 24B; `Problem.StateBudget()` = B |
| Report | `Problem.Report(X)` once, at FE 10,000 | `Problem.Report(X)` after initialization and whenever the answer changes |
| Report contents | at most 96 distinct rows evaluated in this run | same |
| Extra | `Problem.Anchor()` gives a feasible starting solution (1 FE to evaluate) | evaluation j is in state floor(j/B) mod 12; `Problem.DeclareStop()` if you stop early |

Put your class in `templates/` (it is on the MATLAB path after `setupUAVCEC`) or in any folder you add to the path. Do not call PlatEMO metric functions or `FinalizeReports`, and do not compute objectives or constraints outside the counted evaluation.

## Instances

### Track A (static)

`staticCECRun(..., id, ...)` with `id` = 1 to 14. Map files are in `static/upstream/problems/`.

| ID | Map | No-fly zone | Control points | Variables D | Ceiling (m) |
|---:|---|---|---:|---:|---:|
| 1 | City 100 | none | 11 | 27 | 120 |
| 2 | City 100 | yes | 7 | 15 | 120 |
| 3 | City 150 | none | 11 | 27 | 120 |
| 4 | City 70 | yes | 8 | 18 | 120 |
| 5 | Mountain 100 | none | 7 | 15 | 300 |
| 6 | Mountain 100 | central | 7 | 15 | 400 |
| 7 | Mountain 100 | offset | 7 | 15 | 400 |
| 8 | Mountain 200 | none | 5 | 9 | 300 |
| 9 | Mountain 200 | central | 7 | 15 | 400 |
| 10 | Mountain 200 | offset | 7 | 15 | 400 |
| 11 | Suburban 110 | yes | 10 | 24 | 50 |
| 12 | Suburban 120 | none | 7 | 15 | 50 |
| 13 | Suburban 180 | none | 7 | 15 | 50 |
| 14 | Suburban 80 | yes | 10 | 24 | 50 |

Control points include the start and goal, so D = 3 x (control points - 2). Maps 1 and 3 use 11 control points; the field `n` stored in their MAT files (7) is from the original benchmark and is overridden by the evaluator.

### Track B (dynamic)

`cecRun(..., terrain, severity, frequency, ...)`. Instance files are `problems_dynamic/<terrain>/dyn_<t>_<severity>_<frequency>.mat` (with a JSON copy of the same parameters).

| Argument | 1 | 2 | 3 |
|---|---|---|---|
| terrain | city (`c`) | suburban (`s`) | mountain (`m`) |
| severity | low (`lo`) | medium (`md`) | high (`hi`) |
| frequency (B) | slow, 4,800 (`slow`) | medium, 2,400 (`med`) | fast, 960 (`fast`) |

The change frequency changes only how many evaluations each state lasts, not the airspace. The `note` field of the instance files mentions a Python reader; it is not part of this package, and the MATLAB code is the reference implementation.

## Repository layout

```
setupUAVCEC.m, check_installation.m     set-up and installation check
templates/                              starting points for your algorithm
static/                                 Track A
  platemo/STATICUAVCEC.m                  problem definition
  competition/                            counted interface, run and score functions, example algorithm
  competition/reference/                  reference fronts and anchors (objectives only)
  upstream/problems/                      the 14 maps
competition/                            Track B: counted interface, run and score functions, example algorithm
  reference/                              reference fronts of the 108 states (objectives only)
dynuav/                                 Track B problem definition (DYNUAV)
problems_dynamic/                       the 27 instances
organizer/                              ranking scripts used by the organizers
docs/                                   rules and website (preview locally with: cd docs; python3 -m http.server)
```

`SHA256SUMS` lists the checksums of all package files. The reference files are identified by their SHA-256 digests: Track A `c569a37c46b4ca1bde95498cb096ac20587c233818420debf970784146080e55`, Track B `6afe7fba59fe3939a0e30c8f1da9fb7d22a03fdf43eabc507b756b3cf50a7c98`.

## Citation

If you use the problems, please cite:

D. Darlan, O. S. Ajani, A. Paul and R. Mallipeddi, "A multi-objective benchmark for UAV path planning with baseline results," *Swarm and Evolutionary Computation*, vol. 96, art. 101968, 2025. doi:[10.1016/j.swevo.2025.101968](https://doi.org/10.1016/j.swevo.2025.101968)

and PlatEMO: Y. Tian, R. Cheng, X. Zhang and Y. Jin, "PlatEMO: A MATLAB platform for evolutionary multi-objective optimization," *IEEE Computational Intelligence Magazine*, 12(4):73–87, 2017.

## Organizers

Daison Darlan, Rammohan Mallipeddi, Adeyinka P. Adedigba and Oladayo S. Ajani, Kyungpook National University, Republic of Korea.

Contact and submission instructions will be given here at launch.

## Licence

A licence will be added before the package is made public.
