# Competition rules

IEEE CEC 2027 competition on Multiobjective Optimization for UAV Path Planning: Static and Dynamic Challenges.

> Proposed competition. These rules may change until the competition is accepted and launched; the version in this repository at launch is the one that applies.

The competition has two tracks with separate rankings. You may enter one track or both, with the same algorithm or different ones.

## 1. The problems

Every candidate solution is a route for an unmanned aerial vehicle (UAV). The start and goal are fixed; the decision vector lists the coordinates of a few free control points, and the route is the clamped cubic B-spline through the start, the control points and the goal. All variables are real and box-bounded (`Problem.lower`, `Problem.upper`). All objectives are minimized. Each constraint is reported as a value `c <= 0` (feasible), scaled by a fixed constant.

| | Track A: Static | Track B: Dynamic |
|---|---|---|
| Instances | 14 maps | 27 (3 terrains x 3 severities x 3 change frequencies) |
| Variables | 9 to 27 | 23 |
| Objectives | route length, mean altitude | route length, mean altitude, flight risk |
| Constraints | clearance, ceiling, no-fly zone, turning, climbing | clearance, ceiling, hard hazards, turning, climbing |
| Budget per run | 10,000 FEs | 24B FEs: 115,200 / 57,600 / 23,040 (B = 4,800 / 2,400 / 960) |

Instance lists are in the [README](../README.md#instances). The MATLAB implementation in this repository is the definition of the problems.

## 2. Counting function evaluations

- One function evaluation (FE) is one row passed to `Problem.Evaluation` (or created by `Problem.Initialization`). Repeated evaluations of the same solution count again. Evaluating the static anchor counts.
- An algorithm may not exceed its budget. Track A runs must use exactly 10,000 FEs. Track B runs use at most 24B FEs; a run that ends early must call `Problem.DeclareStop()`.
- Objective and constraint values may be obtained only through the counted evaluation. You may read the public instance geometry (terrain, no-fly zones, hazard definitions) to build candidate solutions, but you may not compute objective or constraint values with it or with any other copy of the evaluator.
- Not allowed: banks of routes optimized in advance, learning or tuning that carries information between the official runs, evaluations of future Track B states, modifying the budget, clock or ledger, and calling PlatEMO metric functions or `FinalizeReports`.

## 3. Reporting solutions

The score is computed from the solutions your algorithm *reports*, not from its final population.

- A report is a matrix of at most 96 distinct decision vectors, each evaluated earlier in the same run (exactly as returned in `Population.decs`). An empty report is `zeros(0, Problem.D)`. Reporting costs no FE and returns no information.
- **Track A:** call `Problem.Report(X)` exactly once, when `Problem.FE` equals 10,000.
- **Track B:** call `Problem.Report(X)` after initialization and whenever your current answer changes. The latest report made at or before each checkpoint is the one scored.
- The organizers re-evaluate reported solutions independently. Infeasible reported solutions receive no credit.

## 4. Track A score

Let R be the empirical reference front of the instance (feasible nondominated objective vectors from an extensive search; it is not the true Pareto front). Objectives are normalized with the ideal point z and range s of R: f' = (f - z) / s. The reference point is

r = max{(1.1, 1.1), f'(anchor) + (0.1, 0.1)} (component-wise),

so the hypervolume box always contains the anchor. The run score is

q = HV(feasible nondominated reported solutions; r) / HV(R; r).

A run with no feasible reported solution scores 0. Points outside the box add nothing. The score is not capped at 1. Tight-box HV (r = (1.1, 1.1)) and bounded IGD+ are reported as additional information but do not affect the ranking.

## 5. Track B clock and score

- The problem has 12 physical states (departure times 0, 10, ..., 110 s). Evaluation number j (counting from 0) is computed in state floor(j / B) mod 12. Batches that cross a state boundary are split in row order. Changes are not announced; the algorithm knows B (`Problem.StateBudget()`) and the FE count (`Problem.FE`).
- A run lasts two cycles of 12 states (24B FEs). The first cycle is not scored.
- In the second cycle each state has five checkpoints, at 0%, 25%, 50%, 75% and 100% of its B evaluations (60 checkpoints). At each checkpoint the latest report is evaluated in that checkpoint's state. A report made exactly on a state boundary is scored in both states.
- Checkpoint score: u = 1 / (1 + d) if the report contains a feasible solution, where d is the IGD+ between its feasible solutions and the reference front of that state, after normalizing with the reference's ideal point and range; otherwise u = 0.
- The run score is the mean of the 60 checkpoint scores. Constrained average HV, feasibility rate and IGD+ are reported as additional information.

## 6. Ranking

- Each entry is run 10 times on every instance of its track, with a common list of seeds fixed by the organizers before the competition starts.
- The track score is the mean run score over all instances and runs, each instance with equal weight. Higher is better. Exactly equal scores share a rank.
- Only complete sets of valid runs are ranked. A run that exceeds the budget, reports unevaluated or duplicate solutions, or ends early without `DeclareStop` is invalid. A run that finds no feasible solution is valid and keeps the score it achieved. Organizer infrastructure failures are rerun with the same seed.

## 7. What to submit

- Source code of the algorithm (a PlatEMO `ALGORITHM` class; see `templates/`), with installation instructions.
- The configuration used for each track: population size and any parameters.
- Any tuning performed and any external resources or toolboxes used.
- A short description of the method and contact details.

The organizers run every entry themselves, with the fixed versions of the evaluators and reference files in this repository. Entering the competition is separate from submitting a paper to the congress. Winning entries will be made public where the entrants agree.
