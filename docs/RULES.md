# Competition rules

IEEE CEC 2027 competition on Multiobjective Optimization for UAV Path Planning: Static and Dynamic Challenges.

> Accepted competition at IEEE CEC 2027. These rules may be clarified until the competition opens on 25 January 2027; the version in this repository on that date is the one that applies.

Participants may enter one or both tracks using the same algorithm or different algorithms. The tracks are ranked independently.

## 1. The problems

Each candidate solution represents a three-dimensional flight path for an unmanned aerial vehicle (UAV). Both tracks use a clamped cubic B-spline for the en-route portion of the path. In Track A, the decision variables specify the coordinates of the intermediate control points, with fixed start and goal positions. In Track B, seven free control points are supplemented by two variables specifying the altitudes at the end of take-off and beginning of landing. All variables are real-valued and subject to box bounds (`Problem.lower`, `Problem.upper`). All objectives are minimized. The five inequality constraints are scaled by fixed constants and are satisfied when `c <= 0`.

| | Track A: Static | Track B: Dynamic |
|---|---|---|
| Instances | 14 maps | 27 (3 terrains x 3 severities x 3 change frequencies) |
| Variables | 9 to 27 | 23 |
| Objectives | path length, mean flight altitude | path length, mean flight altitude, flight risk |
| Constraints | clearance, ceiling, no-fly zone, turning, climbing | clearance, ceiling, hard hazards, turning, climbing |
| Budget per run | Exactly 10,000 FEs | At most 24B FEs: 115,200 / 57,600 / 23,040 (B = 4,800 / 2,400 / 960) |

Instance lists are in the [README](../README.md#instances). The MATLAB implementation in this repository defines the benchmark problems.

## 2. Counting function evaluations

- One function evaluation (FE) is counted for each row evaluated through `Problem.Evaluation` (or generated and evaluated by `Problem.Initialization` in Track B). Repeated evaluations of the same solution and evaluation of the optional static anchor each count towards the budget.
- An algorithm may not exceed its budget. Track A runs must use exactly 10,000 FEs. Track B runs use at most 24B FEs; a run that ends early must call `Problem.DeclareStop()`.
- Objective and constraint values may be obtained only through the counted evaluation. You may read the public instance geometry (terrain, no-fly zones, hazard definitions) to build candidate solutions, but you may not compute objective or constraint values with it or with any other copy of the evaluator.
- Precomputed banks of optimized paths, transfer of learned or tuned information between official runs, evaluations of future Track B states, modification of the budget, state schedule or reporting ledger, and calls to PlatEMO metric functions or `FinalizeReports` are prohibited.

## 3. Reporting solutions

The score is computed from the solutions your algorithm *reports*, not from its final population.

- A report is a matrix of at most 96 distinct decision vectors, each evaluated earlier in the same run (exactly as returned in `Population.decs`). An empty report is `zeros(0, Problem.D)`. Reporting costs no FE and returns no information.
- **Track A:** call `Problem.Report(X)` exactly once, when `Problem.FE` equals 10,000.
- **Track B:** call `Problem.Report(X)` after initialization and whenever the current reported solution set changes. The latest report made at or before each checkpoint is used for scoring.
- The organizers re-evaluate reported solutions independently. Infeasible reported solutions receive no credit.

## 4. Track A score

Let R denote the empirical reference front of the instance, consisting of feasible nondominated objective vectors obtained through an extensive search. It is an approximation, not the known true Pareto front. Both the reported and reference objective vectors are normalized using the ideal point z and objective-wise ranges s of R: `f' = (f - z) / s`. The reference point is

r = max{(1.1, 1.1), f'(anchor) + (0.1, 0.1)} (component-wise),

so the hypervolume box always contains the anchor. The run score is

q = HV(feasible nondominated reported solutions; r) / HV(R; r).

A run with no feasible reported solution receives zero. Points outside the hypervolume reference box contribute nothing. A report attaining a larger hypervolume than R receives a score greater than 1. The HV ratio with the fixed normalized reference point (1.1, 1.1) and the bounded score derived from normalized IGD+ are reported as supplementary measures and do not affect the ranking.

## 5. Track B clock and score

- The problem has 12 physical states (departure times 0, 10, ..., 110 s). Evaluation number j (counting from 0) is computed in state floor(j / B) mod 12. Batches that cross a state boundary are split in row order. Changes are not announced; the algorithm knows B (`Problem.StateBudget()`) and the FE count (`Problem.FE`).
- The full evaluation schedule comprises two cycles of 12 states (24B FEs). The first cycle is a warm-up and is not scored.
- In the second cycle each state has five checkpoints, at 0%, 25%, 50%, 75% and 100% of its B evaluations (60 checkpoints). At each checkpoint, the most recent report submitted at or before that checkpoint is independently re-evaluated in the corresponding physical state. At a boundary between two scored states, the same report is evaluated separately in both states.
- Checkpoint score: `u = 1 / (1 + d)` if the re-evaluated report contains at least one feasible solution, where d is IGD+ between the feasible reported objective vectors and the empirical reference front of that state. Both sets are normalized using that reference front's ideal point and objective-wise ranges. Otherwise, `u = 0`. Missing and empty reports also receive zero.
- If a run terminates before its budget is exhausted, it must call `Problem.DeclareStop()`. Checkpoints strictly after the declared termination receive zero; checkpoints up to and including termination are scored normally.
- The run score is the arithmetic mean of all 60 checkpoint scores, including zero scores after early termination. Constrained average HV, the proportion of checkpoints with at least one feasible reported solution, and checkpoint IGD+ are supplementary measures and do not affect the ranking.

## 6. Ranking

- Each entry is run 10 times on every instance of its track, with a common list of seeds fixed by the organizers before the competition starts.
- The track score is the mean run score over all instances and runs, each instance with equal weight. Higher is better. Exactly equal scores share a rank.
- Only complete sets of valid runs are ranked. A run that exceeds its budget, reports unevaluated or duplicate decision vectors, fails to complete the required Track A budget, or terminates early in Track B without calling `Problem.DeclareStop()` is invalid. A run that finds no feasible solution is valid and keeps the score it achieved. Organizer infrastructure failures are rerun with the same seed.

## 7. What to submit

- Source code of the algorithm (a PlatEMO `ALGORITHM` class; see `templates/`), with installation instructions.
- The configuration used for each track: population size and any parameters.
- Any tuning performed and any external resources or toolboxes used.
- A short description of the method and contact details.

The organizers run every entry themselves, with the fixed versions of the evaluators and reference files in this repository. Entering the competition is separate from submitting a paper to the congress. Winning entries will be made public where the entrants agree.
