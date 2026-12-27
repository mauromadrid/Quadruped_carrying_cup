# Simulation speed: where the time goes (2026-12-12)

Measured on the 8-core laptop, R2026a, `walkRun('TROT', 0, ...)` (trot in place,
controller D, planning REAL, plant SIM, all model references in Accelerator).
Tools: Simulink Profiler (`sim(in)` with `Profile` on, data in
`out.SimulationMetadata.TimingInfo.ProfilerData`) and Solver Profiler
(`solverprofiler.profileModel`).

## Before (G2 commit 11d7978): 1 s of trotting = 101 s wall

| Phase | Wall time | Share |
|---|---|---|
| Compile and model-reference up-to-date checks | 35 s | 35 % |
| Simulation | 66 s | 65 % |

Inside the 66 s of simulation:

| Where | Share | Why |
|---|---|---|
| Plant model (Simscape Mechanics) | 88 % | about 196,000 evaluations per simulated second, 0.26 ms each |
| Plant wrapper, rate transitions, logging | 9 % | |
| Controller D, planning, mission, perception, lidar | < 0.5 % | |

Why the plant is evaluated so often:

| Cause | Plant evaluations per simulated second | Share |
|---|---|---|
| Jacobian rebuilt at every solver restart: 1,048 restarts (one per 1 ms command), each perturbing all 112 states | 117,000 | 47 % |
| Newton corrector iterations, about 5 per step over 12,400 steps | 65,000 | 26 % |
| Major-step outputs | 12,400 | 6 % |

The 12,400 steps (81 µs average against a 1 ms cap) come from rejected steps. The
Solver Profiler puts every rejection on the motor rotor inertia states (the
Rotational Multibody Interface networks, 38 of the 112 states).

## Changes and effect (2 s trot in place, wall time of the simulation phase)

| Step | Wall | RTF | Note |
|---|---|---|---|
| G2 baseline | 123 s | 0.016 | 112 states |
| Rotor inertia as stateless Inertia blocks on 18 joints | 35 s | 0.057 | 59 states, 3.5x fewer steps |
| Controller at 500 Hz (TS_CTRL, IFACE 1.2) | 21 s | 0.096 | half the restarts |
| Gripper keeps its network (fixes limp-robot stall), softer joint stops | 28 s | 0.073 | adopted |

No fall in any of them. Tried without gain: ode23t, sparse or analytical Jacobian,
fast solver reset, softer foot contact, AbsTol 1e-4, fewer stair contact bricks
(5 %), first-order torque input filters. The 1 ms fixed-step Simscape local solver
does not build with the in-plant PD loop.

## After: where the time goes now (1 s, profile before the gripper fix)

| Where | Share of simulation |
|---|---|
| Jacobian at the 500 command restarts per second | about 70 % |
| Integration steps (Newton iterations) | about 20 % |
| Major-step outputs | about 8 % |

Fixed cost per run is still about 20–35 s of model-reference checks.

## What is left to try

1. Fewer plant evaluations per restart: the Jacobian is built by perturbing each
   continuous state through the model-reference boundary; Simscape cannot hand
   its own Jacobian across it.
2. A cheaper plant evaluation (19 joints, 29 contact pairs).
3. Skip the up-to-date check for repeated runs of an unchanged model.
