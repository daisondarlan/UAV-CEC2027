# Multiobjective Optimization for UAV Path Planning: Static and Dynamic Challenges

Competition at the IEEE Congress on Evolutionary Computation (CEC) 2027, Edinburgh, Scotland, UK, 25–28 July 2027.

This repository provides a suite of constrained multiobjective optimization problems based on three-dimensional unmanned aerial vehicle (UAV) path planning. The competition examines how effectively optimization algorithms find feasible solutions, approximate Pareto fronts and adapt to environmental changes. Flight paths are represented using clamped cubic B-splines, subject to geometric and flight constraints.

Participants may enter one or both tracks:

| | Track A: Static optimization | Track B: Dynamic optimization (DYNUAV) |
|---|---|---|
| Instances | 14 | 27 |
| Decision variables | 9–27 | 23 |
| Objectives (minimized) | Path length, mean flight altitude | Path length, mean flight altitude, flight risk |
| Inequality constraints | 5 | 5 |
| Evaluation budget per run | Exactly 10,000 FEs | At most 24B FEs, where B is the number of evaluations per state |
| Run score | Hypervolume ratio relative to an empirical reference front | Mean of 60 checkpoint scores derived from normalized IGD+ |

The tracks are ranked independently. All variables are real-valued, and specialized knowledge of UAV path planning is not required. The package includes the problem instances, MATLAB evaluators, example algorithms, scoring functions and templates for competition entries.

[Competition website](https://daisondarlan.github.io/UAV-CEC2027/) (including interactive 3-D visualizations) · [Competition rules](docs/RULES.md)

> The competition opens on 25 January 2027. Entrants are encouraged, but not required, to submit a paper to the associated [special session](https://daisondarlan.github.io/cec2027-autonomous-systems/) (full paper deadline 28 February 2027).

## Requirements

- MATLAB (tested with R2023a).
- [PlatEMO](https://github.com/BIMK/PlatEMO), installed separately. The package was tested with PlatEMO commit `d25e65d1ffba58dbf4d7e1b5259786187d12968a`; official runs use that version.
- Python 3 (standard library only) is needed only for the ranking scripts in `organizer/`.

## Quick start

Start a fresh MATLAB session with the repository root as the current folder. Run the setup function and, optionally, the installation check:

```matlab
setupUAVCEC('/path/to/PlatEMO')        % folder that contains platemo.m
check_installation('/path/to/PlatEMO') % optional, a few minutes
```

The following examples run and score the supplied NSGA-II variants on one instance of each track. They illustrate the competition interface and are not intended as recommended methods:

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

The arguments are `staticCECRun(algorithm, instance, populationSize, seed, referenceFile, referenceHash)` and `cecRun(algorithm, terrain, severity, frequency, populationSize, seed)`. The scoring functions independently re-evaluate the reported solutions after the run, as the organizers will do for official entries. Scores must not be accessed during optimization.

## Exploring the problems in the PlatEMO GUI

The problems can also be selected in the PlatEMO GUI and solved with PlatEMO's own algorithms. This is intended for exploring the problems; GUI results are not competition scores.

**Installation (once).** Run

```matlab
installPlatEMOGUI('/path/to/PlatEMO')   % installPlatEMOGUI(..., 'remove') undoes it
```

This copies two problems, `UAVStatic` (Track A) and `UAVDynamic` (Track B), into `Problems/Multi-objective optimization/UAV-CEC2027` inside PlatEMO. Both use the competition problem definitions unchanged. Run it again after updating this package.

**Starting the GUI (each MATLAB session).**

```matlab
setupUAVCEC('/path/to/PlatEMO')
platemo()
```

If the GUI was already open before an update, close it and run `clear classes` before these two lines.

**Running an instance.**

1. Open the Test module (a single run with a plot of the population) or the Experiment module (several algorithms and runs, with a table of metric values).
2. Under *Number of objectives* select **multi**, under *Encoding scheme* **real**, and under *Special difficulties* **constrained**. For `UAVDynamic`, also select **dynamic**; the algorithm list then shows PlatEMO's dynamic algorithms.
3. Select an algorithm and the problem `UAVStatic` or `UAVDynamic`.
4. Set the population size `N` and the problem parameters (table below). Leave `M` and `D` empty.
5. Click *Start*. In the Experiment module, choose the metric (HV, IGD or IGDp) in the result display.

| | `UAVStatic` | `UAVDynamic` |
|---|---|---|
| Parameters | `instance` (1–14); `anchor` (1 places the anchor in the initial population, 0 does not) | `terrain` (1 city, 2 suburban, 3 mountain), `severity` (1 low, 2 medium, 3 high), `frequency` (1 slow, 2 medium, 3 fast) |
| Budget (`maxFE`) | Fixed at 10,000 | Fixed at 24B = 115,200, 57,600 or 23,040 for slow, medium or fast changes |
| Environmental changes | — | After every B = 4,800, 2,400 or 960 evaluations, independent of `N`, as in the competition |
| HV | Track A score formula: competition normalization and the reference point that includes the anchor | Per state, competition normalization, reference point (1.1, 1.1, 1.1), averaged over the states |
| IGD, IGDp (IGD+) | Between the feasible solutions and the empirical reference front, competition normalization | Per state against that state's empirical reference front, competition normalization, averaged over the states with a feasible solution |

Notes:

- The budget is set by the problem. A different value entered in the `maxFE` field is replaced when the run starts; the field itself is not updated. A note is printed in the MATLAB command window (not when *Parallel execution* is ticked, because the runs then take place on parallel workers). The FE column of the Experiment module shows the budget that applies.
- The empirical reference front of a static map is drawn as black dots in the Test module.
- In Track B, IGDp corresponds to the competition score: the checkpoint score is 1/(1 + IGD+). The HV reference point (1.1, 1.1, 1.1) is tight, so HV stays at zero until solutions come close to the reference front, which is common in the city instances.
- A metric value of NaN means that no feasible solution was found (in Track B, in any state). In Track B, states without a feasible solution are left out of the IGD and IGDp averages, whereas the competition scores such checkpoints as zero; GUI values can therefore look better than the competition score would be.
- Dynamic algorithms in PlatEMO return the population before each change together with the final population. Algorithms without a change response, such as NSGA-II, return only the final population.
- Some of PlatEMO's dynamic algorithms assume that feasible solutions are available when the environment changes; SGEA, for example, stops with an error when none is.
- GUI runs do not collect reports, and the last generation may exceed the budget slightly. Use `staticCECRun`/`staticCECScore` and `cecRun`/`cecScore` (see the quick start) to check an entry under the competition protocol.

The same problems can be run from the command line without specifying `maxFE`, for example `platemo('algorithm',@NSGAII,'problem',{@UAVStatic,7},'N',40)` or `platemo('algorithm',@DNSGAII,'problem',{@UAVDynamic,2,2,3},'N',40)`.

## Writing your algorithm

Each entry must be implemented as a PlatEMO `ALGORITHM` class. The following templates can be adapted to your method:

- [`templates/MyStaticAlgorithm.m`](templates/MyStaticAlgorithm.m) for Track A
- [`templates/MyDynamicAlgorithm.m`](templates/MyDynamicAlgorithm.m) for Track B

Both templates are executable without modification and include comments explaining the requirements of the counted evaluation and reporting interface.

| | Track A | Track B |
|---|---|---|
| Evaluate | `Problem.Evaluation(X)`; one FE per row | `Problem.Evaluation(X)` or `Problem.Initialization(N)`; one FE per row |
| Budget | exactly `Problem.maxFE` = 10,000 | at most `Problem.maxFE` = 24B; `Problem.StateBudget()` = B |
| Report | `Problem.Report(X)` once, at FE 10,000 | `Problem.Report(X)` after initialization and whenever the reported solution set changes |
| Report contents | at most 96 distinct decision vectors evaluated in the same run | same |
| Additional interface | `Problem.Anchor()` gives a feasible starting solution (1 FE to evaluate) | evaluation j is in state floor(j/B) mod 12; `Problem.DeclareStop()` if you stop early |

Place your class in `templates/` (added to the MATLAB path by `setupUAVCEC`) or in another folder on the MATLAB path. You may choose the population size, initialization, variation operators, constraint-handling method and archiving strategy. Do not call PlatEMO metric functions or `FinalizeReports`, and obtain objective and constraint values exclusively through the counted evaluation interface. In Track B, an early stop must be declared using `Problem.DeclareStop()`; checkpoints strictly after termination receive zero. See the [competition rules](docs/RULES.md) for the full protocol.

## Instances

### Track A (static)

The static track uses the 14 maps of the published benchmark, with competition-specific modifications. Randomized repair is replaced by deterministic, conservative constraint evaluation. Start and goal altitudes are adjusted where necessary, and instances 1 and 3 use more control points than in the original benchmark. Each instance provides an optional feasible starting solution (the anchor), whose evaluation counts as one FE. The competition formulation and evaluation protocol differ from those of the original publication.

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

Each terrain–severity combination defines 12 physical states, corresponding to departure times of 0, 10, ..., 110 seconds. The en-route spline has seven free control points; two additional variables define the take-off and landing leg altitudes. The change frequency determines the number of FEs available in each state, not the underlying physical scenario. The full schedule comprises two cycles of 12 states, of which only the second is scored. The `note` field of the instance files mentions a Python reader; it is not part of this package, and the MATLAB code is the reference implementation.

## Repository layout

```
setupUAVCEC.m, check_installation.m     set-up and installation check
templates/                              starting points for your algorithm
installPlatEMOGUI.m, gui/               optional: the problems in the PlatEMO GUI (exploration only)
static/                                 Track A
  platemo/STATICUAVCEC.m                  problem definition
  competition/                            counted interface, run and score functions, example algorithm
  competition/reference/                  empirical reference data and anchors
  upstream/problems/                      the 14 maps
competition/                            Track B: counted interface, run and score functions, example algorithm
  reference/                              reference fronts of the 108 states (objectives only)
dynuav/                                 Track B problem definition (DYNUAV)
problems_dynamic/                       the 27 instances
organizer/                              ranking scripts used by the organizers
docs/                                   rules and website (preview locally with: cd docs; python3 -m http.server)
```

`SHA256SUMS` records the checksums of the listed participant-package files (the website and rules in `docs/` are not included). From the repository root, run `sha256sum -c SHA256SUMS` on a system with the SHA-256 command-line utility to verify those files. The reference files are identified by their SHA-256 digests: Track A `c569a37c46b4ca1bde95498cb096ac20587c233818420debf970784146080e55`, Track B `6afe7fba59fe3939a0e30c8f1da9fb7d22a03fdf43eabc507b756b3cf50a7c98`.

## Evaluation and submission

The organizers evaluate each entry using ten independent runs per instance with a common list of seeds. All instances have equal weight in the track ranking. The reference fronts are empirical approximations, not known true Pareto fronts. For Track A, the hypervolume ratio may exceed 1; for Track B, each checkpoint score is between 0 and 1. See the [competition rules](docs/RULES.md#4-track-a-score) for the definitions and ranking procedure.

The full workload for one entry is:

| | Track A | Track B |
|---|---:|---:|
| Runs | 140 | 270 |
| Optimization FEs (full budget) | 1,400,000 | 17,625,600 |
| Independent scoring FEs (maximum) | 13,440 | 1,555,200 |

Participants submit runnable source code, installation instructions, the algorithm configuration, details of tuning and external dependencies, a short method description and contact details. Entry does not require a paper. Participants are encouraged to submit a paper on their method to the IEEE CEC 2027 special session [Evolutionary Computation for Planning, Navigation and Autonomous Systems](https://daisondarlan.github.io/cec2027-autonomous-systems/), which is organized together with this competition (full paper deadline 28 February 2027).

## Citation

If you use the problems, please cite:

D. Darlan, O. S. Ajani, A. Paul and R. Mallipeddi, "A multi-objective benchmark for UAV path planning with baseline results," *Swarm and Evolutionary Computation*, vol. 96, art. 101968, 2025. doi:[10.1016/j.swevo.2025.101968](https://doi.org/10.1016/j.swevo.2025.101968)

and PlatEMO: Y. Tian, R. Cheng, X. Zhang and Y. Jin, "PlatEMO: A MATLAB platform for evolutionary multi-objective optimization," *IEEE Computational Intelligence Magazine*, 12(4):73–87, 2017.

## Organizers

- Daison Darlan, Three Major Convergence Research Institute and School of Artificial Intelligence, Kyungpook National University, Daegu, Republic of Korea
- Adeyinka P. Adedigba, School of Artificial Intelligence, Kyungpook National University, Daegu, Republic of Korea
- Oladayo S. Ajani, School of Computer Science, Kyungpook National University, Daegu, Republic of Korea
- Rammohan Mallipeddi, School of Artificial Intelligence and School of Electronics Engineering, Kyungpook National University, Daegu, Republic of Korea
- Ponnuthurai Nagaratnam Suganthan, KINDI Center for Computing Research, Qatar University, Doha, Qatar

Contact: Daison Darlan, darlan.daison@knu.ac.kr. Instructions for submitting entries will be given here when the competition opens on 25 January 2027.

## Special session

The competition is associated with the IEEE CEC 2027 special session [Evolutionary Computation for Planning, Navigation and Autonomous Systems](https://daisondarlan.github.io/cec2027-autonomous-systems/) ([call for papers](https://daisondarlan.github.io/cec2027-autonomous-systems/CEC2027_Special_Session_CFP.pdf)). Papers are submitted through [EDAS](https://edas.info/N35695) by 28 February 2027, choosing the session title as the research topic. A paper is not required to enter the competition, and entries are evaluated independently of paper review. Because the paper deadline comes before the code deadline, papers report results obtained with this package and its scoring functions; official competition results are computed by the organizers after 31 May 2027.

## Licence

A licence will be added before the package is made public.
