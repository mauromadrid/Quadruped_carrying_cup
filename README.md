# Quadruped robot with manipulator (MathWorks Global Student Challenge 2026)

Unitree B2 quadruped with a Unitree Z1 arm, modelled in Simscape Multibody and controlled from Simulink/Stateflow, for four tasks: a 360-degree scan, climbing and descending stairs, carrying a cup of water on the stairs, and a scoped table tennis task.

Status: G0 (tooling and walking skeleton). Design documents live in `docs/`:

- `docs/handoff.md`: current state, how to run and test, open problems (start here)
- `docs/reference/challenge-brief.md`: challenge rules, scoring and deliverables
- `docs/reference/decisions.md`: decision log
- `docs/design/`: robot model, control architecture, agent roster, requirements and metrics, fun task, interface contracts, milestones
- `docs/gates/`: gate reports

## Quick start (MATLAB R2026a)

```matlab
setupProject          % paths, Simulink Agentic Toolkit, interface dictionary
fetchUnitreeDescriptions   % once: robot URDFs and meshes into third_party/ (git-ignored)
runTests              % metric unit tests + interface compliance + smoke suite + plant
out = sim(makeSimInput(defaultCfg()));   % run b2z1_top (all stubs by default)
run = metrics.loadRun(out);
metrics.runOutcome(run)
```

## Saved runs and plots
`walkRun` and `keepUpRun` store every simulation in `results/runs` (one .mat per run: all logged signals, settings, code version).
```matlab
walkRun('TROT', 2, 11, 'Controller', 'W', 'CupHeld', true, 'Watch', true);   % Watch: signals live in the Simulation Data Inspector
openRun('list')            % saved runs
plotRun                    % newest run: states, torques, feet, cup, estimate against ground truth, tracking errors (commanded minus ground truth)
plotRun('S17', 'Save', true)            % newest run with S17 in its name, also as PNG in results/plots
plotRun('S17', 'Time', [19.5 25.9])     % only this time window (s)
plotRun('S17', 'Replay', true)          % run without a filter: replay it offline on the sensors
replayRun('S17_up')                     % 3-D video in results/videos: robot, true and detected stairs, both lidars, body camera, spill margin
replayRun('S17_up', 'Frame', 15)        % one picture at t = 15 s
```

## Use of AI
Claude Code built the code, models, tests and documents, working as the agents of `docs/design/agent-roster.md`; Mauro set the goals, reviewed every stage and approved every commit. A hook logs every agent action to `docs/ai-usage/action-log.jsonl`, and `aiUsageReport` turns that log and the git history into [docs/ai-usage/AI_USAGE.md](docs/ai-usage/AI_USAGE.md), which maps every component to the work that built it.
## Repository layout

| Path | Contents |
|---|---|
| `interfaces/` | `defineInterfaces.m` (buses, enums, constants, shared config set -> `interfaces.sldd`), `portSpec.m` (root ports of every subsystem), `checkIfaceVersion.m` |
| `models/b2z1_top.slx` | Top model: one label-mode variant subsystem per slot (TestInputs, Plant, StateSource, Perception, Mission, Planning, RLResidual, Control) |
| `models/stubs/` | Generated stubs with the real ports and constant, valid data |
| `models/<area>/` | Owner models (plant, estimation, perception, mission, planning, rl, control, test) |
| `params/` | `defaultParams.m`, `defaultCfg.m` (variant and scenario choice), `makeSimInput.m` |
| `+metrics/` | Shared metric functions (`loadRun`, `runOutcome`, `spillMargin`, `waiterError`, ...) |
| `tests/` | `metrics/` unit tests, `interfaces/tInterfaceCompliance.m`, `smoke/` suite |
| `tools/build/buildSkeleton.m` | Regenerates stubs, placeholders and the top model from `portSpec.m` |
| `robot/b2z1.urdf` | Composed B2 + Z1 + gripper description (`tools/plant/composeB2Z1Urdf.m`) |
| `tools/plant/` | Plant generator `buildPlant.m` (writes `models/plant/b2z1_plant.slx`), URDF fetch/compose, `b2z1Tree` (rigidBodyTree), arm-mount sweep, stand harness |
| `tools/hooks/log-action.ps1` | Claude Code hook writing the AI usage record to `docs/ai-usage/action-log.jsonl` |

## Credits

- Robot descriptions (URDF, meshes, inertials) of the Unitree B2 and Z1: [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros), BSD-3-Clause, commit 9f64f728. Fetched by `tools/plant/fetchUnitreeDescriptions.m`, composed by `tools/plant/composeB2Z1Urdf.m`.
- Leg armature and joint damping values: Unitree's B2 model in [unitreerobotics/unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), commit 1eb6642e.
