# MPC solver development plan

This working proposal aims to make GTSAM reliable and predictable in a
receding-horizon control loop. Use acados as the primary end-to-end reference.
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
