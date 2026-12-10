# Quadruped robot with manipulator (MathWorks Global Student Challenge 2026)

Unitree B2 quadruped with a Unitree Z1 arm, modelled in Simscape Multibody and controlled from Simulink/Stateflow, for four tasks: a 360-degree scan, climbing and descending stairs, carrying a cup of water on the stairs, and a scoped table tennis task.

Status: G0 (tooling and walking skeleton). Design documents live in `docs/`:

- `docs/reference/challenge-brief.md`: challenge rules, scoring and deliverables
- `docs/reference/decisions.md`: decision log
- `docs/design/`: robot model, control architecture, agent roster, requirements and metrics, fun task, interface contracts, milestones
- `docs/gates/`: gate reports

## Quick start (MATLAB R2026a)

```matlab
setupProject          % paths, Simulink Agentic Toolkit, interface dictionary
runTests              % metric unit tests + interface compliance + smoke suite
out = sim(makeSimInput(defaultCfg()));   % run b2z1_top (all stubs by default)
run = metrics.loadRun(out);
metrics.runOutcome(run)
```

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
| `tools/hooks/log-action.ps1` | Claude Code hook writing the AI usage record to `docs/ai-usage/action-log.jsonl` |

Robot descriptions will come from [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros) (BSD-3-Clause), credited here once imported.
