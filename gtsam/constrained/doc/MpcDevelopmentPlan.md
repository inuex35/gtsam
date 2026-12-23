# MPC solver development plan

This working proposal aims to make GTSAM reliable and predictable in a
receding-horizon control loop. Use acados as the primary end-to-end reference.
Use DAQP as the primary reference for dense QPs after condensing.
Select improvements from measured failures, control quality and latency.
This proposal has not been adopted as an upstream roadmap.

## First PR — Reproducible closed-loop linear MPC

Extend the coverage of the [QP benchmark](QpBenchmark.md), which measures
independent solves. Start with a discrete double integrator with bounded
acceleration and velocity, quadratic tracking and input costs, and a terminal
cost. Specify the model, weights, bounds, sample time, reference sequence,
initial state and deterministic disturbances in a shared fixture.

- Track a reference step that activates and releases input bounds. Add a
  disturbance during tracking and a separate deliberately infeasible case.
- At every tick, update the measured state and reference, solve, apply the
  first control and advance the simulated plant. Record failures before
  applying any fallback. Include a test that rejects stale or invalid commands.
- Compare GTSAM ActiveSetSolver with acados using a documented HPIPM
  configuration. Keep acados optional and provide a reproducible comparison
  script. Use OSQP as an optional QP-level diagnostic.
- Compare cold starts with reuse of the previous solution. Document which
  trajectories, multipliers and active rows each solver actually reuses.
  Verify stage and constraint identities before shifting state. Include a
  cold restart after a failed solve.

## Comparison protocol

Run each controller in its own closed loop to measure tracking and control
effort. Also replay an identical sequence of measured states and references
to compare solver outputs and timing on the same problems. Match dynamics,
discretization, horizon, cost scaling, bounds and terminal terms. Check
feasibility and objective values independently in the original coordinates.
Report first-input differences on problems with a unique optimum.

Separate offline code generation, compilation, setup and first solve from
steady-state timing. Measure elapsed time from state availability to a
validated command, including data updates and any retries. Report preparation
time separately when work moves outside that interval. Record solver versions,
build flags, CPU, threads, condensing, tolerances, warm-up and sample counts.

Report median, p99 and observed maximum latency, missed control deadlines,
solver failures, maximum constraint violation, tracking RMSE and control
effort. Set the deadline and accuracy thresholds before running comparisons.
Include failed ticks in the results. Keep correctness checks in CI and run
performance comparisons on documented hardware.

## Dense QP milestone

The local double-integrator prototype met the initial 1 ms median target
by eliminating the predicted states before solving. At 40 stages this leaves
40 acceleration variables and 160 one-sided bounds. Keep the stage-wise
formulation as a correctness reference. Check every predicted state, input
and the original cost after reconstructing the trajectory.

A follow-up run compared GTSAM Dense Dual and DAQP 0.12.1 using the same
condensed matrices, trajectory reconstruction and validation. Each result
covers five 100-tick runs on one CPU core of a Ryzen 5 PRO 4650U. Excluding
each first tick, median controller latency was 444 µs for GTSAM and 85 µs
for DAQP with fresh solvers. Passing the previous active-set state to a new
GTSAM solver took 454 µs. Updating a persistent DAQP workspace took 35 µs
for the full tick. These preliminary measurements include Python dispatch
and validation. The fresh-solver gap warrants separate profiling.

Aim for **under 100 µs median full-tick latency** on the same 40-stage
fixture. Recheck both references in each run. Report p99, maximum and
target-reversal latency alongside the median. Treat this as a development
target on comparable hardware, separate from the 100 ms sampling period.

1. Measure QP assembly, solver construction, internal preparation and
   active-set iterations separately for fresh and repeated solves.
2. Prototype a persistent dense workspace with fixed Hessian and constraint
   coefficients. Update the linear cost and bounds, reusing factorizations
   when valid. Compare against fresh solves after each type of update.
3. Invalidate cached data when coefficients, dimensions or ordering change.
   Exercise infeasible updates and recovery before exposing a public API.
4. Profile remaining Dense Dual costs, including working-set changes at
   target reversals. Evaluate horizon shifting independently of workspace reuse.

## Follow-up PRs

1. Address correctness and recovery failures first. Test infeasibility,
   iteration limits, invalid warm starts and recovery on the next feasible tick.
   Keep application-specific fallback commands under caller control.
2. Profile repeated solves. If setup or updates dominate, evaluate horizon
   shifting, fixed-structure updates and factorization reuse separately.
   Test cache invalidation against fresh solves when model coefficients change.
3. Repeat on a larger linear model and a time-varying tracking problem.
   Accept speedups only after checking feasibility and closed-loop quality.
4. If nonlinear MPC is needed, compare full SQP with acados SQP, then
   evaluate one-step RTI against acados SQP-RTI. Report preparation and
   feedback latency as well as total cycle time.

Keep benchmark, solver changes and public API proposals in separate PRs.
