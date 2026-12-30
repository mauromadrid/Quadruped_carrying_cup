# A quadruped that carries a cup of water up the stairs

**MathWorks Global Student Challenge 2026 · Project #29, Quadruped Robot with a Manipulator**

A Unitree B2 quadruped with a Unitree Z1 arm, modelled in Simscape Multibody and controlled from Simulink and Stateflow. It scans its surroundings, picks a cup of water up from a pedestal, carries it up the stairs and back down without spilling, puts it back, and then returns table tennis balls from a launcher. Claude Code wrote the code, models and tests; Mauro Madrid set the goals, made the design decisions and reviewed the results.

![The robot scans, picks up the cup, climbs with it and descends backward](docs/media/overview.jpg)

*Replays of saved simulations. Orange and blue: points from the front and rear lidar. Red: the stair edges the robot detected. Images 1 to 3 are one mission run; image 4 is a separate flight.*

> **Draft, 30 December 2026.** Results are those available on this date. Everything marked **[TO COME]** is planned, not done.

**Video:** [TO COME] (3 to 5 minutes, YouTube, `#GlobalStudentChallenge2026`)

## Contents

[Problem](#problem) · [Key results](#key-results) · [Approach](#approach) · [MATLAB and Simulink](#how-matlab-and-simulink-were-used) · [Generative AI](#how-generative-ai-was-used) · [Run it](#run-it) · [Repository](#repository-structure) · [Limitations](#limitations) · [Credits](#credits)

## Problem

Legged robots can go where wheels cannot, and an arm lets them do something useful when they get there: inspection, home assistance, search and rescue. Combining the two is hard, because every footstep shakes the arm and every arm movement shifts the balance of the body.

A cup of water makes that coupling visible. The water in our cup sloshes at about 3 Hz, close to the rhythm of the robot's own steps, and it spills once it rises 2 cm at the wall. The [challenge project](https://mathworks.github.io/MATLAB-Simulink-Challenge-Project-Hub/projects/Quadruped%20Robot%20with%20a%20Manipulator/) asks for four tasks:

| Task | What we require of it |
|---|---|
| 1. Scan the surroundings | Map at least 95 % of the ground from 0.5 to 4 m in under 10 s, and measure the stairs |
| 2. Go upstairs | Climb **and descend** six steps of 17 cm, using only the stairs the robot measured itself |
| 3. Hold a cup of water on the stairs | Pick up a 0.5 kg cup and carry it up and down without a spill |
| 4. A task of our own | Table tennis: keep the ball up, then return balls from a launcher |

A Stateflow chart joins them into one mission. Each task has numbered requirements with pass levels, written before the controllers: a "Must" level that has to be met and a stricter "Should" level to aim for. See [requirements and metrics](docs/design/requirements-and-metrics.md).

## Key results

### Where each task stands

| Task | Status | Best evidence so far |
|---|---|---|
| Scan | Working | 95.4 % coverage after a 5 s scan; stair edges within 11 mm |
| Stairs, up and down | Working | Trot descent: 40 of 40 randomised runs meet every stair Must |
| Cup on the stairs | Working | 42 of 42 flights without a fall, a spill or a shin touching a step |
| Table tennis: keep-up | Working | 57 hits in 30 s, ball never lost (Must: 20) |
| Table tennis: returning launched balls | Working | 200 of 200 balls in 20 randomised runs on estimated state, and 20 in a row on a further one (Must: 70 %); an earlier version, 28 December |
| Table tennis: wide, fast (4 to 8 m/s) and spinning balls | Partly working | 15 of 20 balls in 2 randomised runs on estimated state, landing 13 cm (median) from the aim point, no fall |
| Mission: scan, pick up, climb, descend | Working | 21 of 21 runs on estimated state, no fall, no spill |
| Mission: with table tennis | Working | 1 of 1 run of the current version on estimated state, 10 of 10 balls returned, no fall, no spill; 2 of 2 of the version before |
| Learned legs on the stairs (reinforcement learning), compared with our main controller | In progress, not in this repository yet: [status](docs/design/rl-stairs.md) | |
| Reinforcement learning correction for the cup | Not started, **[TO COME]** if kept | |
| Final randomised runs of all controllers, on estimated state | **[TO COME]** | |

"Randomised" means a different friction (0.4 to 0.9), step sizes (±1 cm rise, ±2 cm depth), payload (±20 %) and start position for each numbered seed, so every run can be repeated.

### Results in detail

These were measured while the controller was being developed, each with the version of its date. The final runs will repeat them with one frozen version. "True state" means the controller received the simulator's exact robot state; "estimated" means it used our state estimator on noisy sensors.

| Test | Runs | State | Result | Date |
|---|---|---|---|---|
| 360-degree scan, flat ground | 1 | True | 95.4 % of the 0.5 to 4 m ring, 93.5 % close to the robot, 5.0 s | 12 Dec |
| Stair height map | 1 | True | 0.4 mm RMS error (Must: 3 cm) | 12 Dec |
| Keep-up, standing | 1 | True | 34 hits; ball position known to 5.5 mm or better 100 ms before each hit | 13 Dec |
| Climb with the cup, crawl | 21 | True | 21 arrive, no spill; spill margin 0.43 to 0.61 | 20 Dec |
| Descend with the cup, crawl | 21 | True | 21 arrive, no spill; spill margin 0.46 to 0.73 | 20 Dec |
| Descend at a trot, no cup | 40 | True | 40 meet every stair Must; about 0.6 s per step | 22 Dec |
| Trot with the cup over hidden boards, 2 to 6 cm | 16 | Estimated | 16 without a spill; spill margin 0.55 to 0.71 | 24 Dec |
| Sideways pushes on the stairs at a trot, 200 N up and 300 N down | 21 | Estimated | 21 stay up, 19 meet every stair Must | 26 Dec |
| **Mission: scan, pick up, climb, descend with the cup** | 21 | Estimated | 21 succeed and meet every stair Must; spill margin 0.38 to 0.53; 88 to 92 s | 27 Dec |
| The same on seeds 21 to 24, never used for tuning | 4 | Estimated | 4 succeed | 27 Dec |
| Table tennis, standing, launcher 4 to 6 m/s | 20 | Estimated | 200 of 200 balls returned | 28 Dec |
| **Full mission with table tennis** | 2 | Estimated | 2 succeed, 10 of 10 balls each; predicted ball position at most 25 mm off (Must: 50) | 29 Dec |

Spill margin is 1 when the water is calm and 0 when it reaches the rim (Must: above 0, Should: at least 0.5). The 20 December rows and the 21 missions of 27 December are the 20 randomised seeds plus one nominal run. That mission was improved using ten of its 21 seeds; the other eleven were only flown.

Not everything passes. In the 21 missions of 27 December, 9 runs reach the Should level for the spill margin. The cup angle meets its Must level but not its Should level (2 / 8 deg RMS / largest). In one pushed climb (seed 1) a knee still reaches its limit, and stronger pushes on the stairs still cause falls. The simple baseline controller climbed the stairs in earlier versions but always fell on the way down, and it currently falls at the crawl. Sources: [gate reports](docs/gates/) and [decision log](docs/reference/decisions.md).

### Controller comparison [TO COME]

Three controllers on the same 20 seeds, on estimated state: **D** (simple baseline), **W** (our main controller) and **W+RL** (with the learned cup correction). The table will report stair and cup success, spill margin, water motion, foot slip, peak torque, time per step and computing time. The baseline needs a repair first.

## Approach

```mermaid
flowchart LR
    M["Mission<br/>Stateflow, 50 Hz"] --> PL
    PE["Perception<br/>map, stairs, cup, ball<br/>10 to 100 Hz"] --> PL["Planning<br/>footholds, body, cup path<br/>50 Hz"]
    PE --> M
    PL --> RL["RL cup correction<br/>TO COME"]
    PL --> C
    RL --> C["Control W<br/>MPC 100 Hz, force QP 500 Hz"]
    C --> P["Robot and world<br/>Simscape Multibody"]
    P -->|"lidars, cameras"| PE
    P -->|"IMU, joints, feet"| E["State estimation<br/>EKF, 500 Hz"]
    E --> C
    E --> PL
    E --> PE
    E --> M
```

**Robot and world.** The B2 and Z1 descriptions are combined into one model of 80.3 kg with torque and speed limits, rotor inertia and joint friction. The world has contact with friction, stairs, and a cup whose water is a pendulum tuned to the first slosh mode.

**Scan and perception.** Two lidars, front and rear, build a height map with 5 cm cells while the body turns ±20 degrees. A staircase model is fitted to the map. The planner never sees the true stairs, and it rejects a staircase model that disagrees with where the robot's feet are standing.

**Walking.** The planner picks each foothold from the measured stairs. A model predictive controller (MPC) then plans the foot forces over the next 0.3 s, and a quadratic program (QP) turns them into forces that respect friction and motor torque every 2 ms. The robot can crawl, moving one leg at a time, or trot. It goes down the stairs **backward**, because its knees point backward and its shins would hit the steps if it faced down.

**The cup.** A waiter tilts a tray into the turn instead of holding it level. The robot does the same: the planner tilts the cup to line up with gravity plus the planned acceleration. The hand also moves to damp the water's estimated motion. No sensor sees the water, so an observer estimates it from an IMU at the cup.

**Table tennis.** A model of a stereo camera on the body reports noisy, delayed ball positions. A Kalman filter predicts the ball's flight, a fit of the flight physics to all camera points estimates its spin, and the planner chooses the paddle angle and speed that send it back up over the same point. For balls from a launcher the filter also follows the bounce on the table, and the planner picks where, when and at which angle to hit so that the slowest swing sends the ball to the far half. How the ball leaves the rubber comes from a small network trained on 622 measured hits. The arm swings in joint space, because with the hand held at a fixed angle it is too slow.

**Mission.** The Stateflow chart today:

```mermaid
stateDiagram-v2
    [*] --> STAND
    STAND --> SCAN
    SCAN --> APPROACH_PEDESTAL: stairs found
    SCAN --> WALK: no stairs
    APPROACH_PEDESTAL --> PICK_CUP
    PICK_CUP --> CLIMB: cup lifted
    CLIMB --> AT_TOP: top landing
    AT_TOP --> DESCEND: after 2 s
    DESCEND --> RETURN_CUP: back on the floor
    RETURN_CUP --> PLACE: at the pedestal
    PLACE --> PICK_PADDLE: cup let go
    PICK_PADDLE --> TO_TABLE: paddle in the hand
    TO_TABLE --> PLAY: at the table
    PLAY --> DONE: 6 s without a moving ball
    WALK --> DONE
    APPROACH_PEDESTAL --> FAILED
    PICK_CUP --> NO_CUP: no cup in the hand
    PICK_CUP --> FAILED
    CLIMB --> FAILED
    AT_TOP --> FAILED
    DESCEND --> FAILED
    WALK --> FAILED
```

Every state from RETURN_CUP to PLAY, and NO_CUP, also goes to FAILED on a fault (not drawn).

After the descent the robot puts the cup back on its pedestal, picks up the paddle, turns to the table and returns ten balls. It finds the table's outline in its lidar points and corrects its own position with it.

**[TO COME]:** scanning again when the map is poor, and slowing down when the cup is close to spilling.

**Learned legs on the stairs [IN PROGRESS].** A network trained in MuJoCo moves the leg joints on the stairs, while the arm keeps the cup controller. It is compared with our main controller on the same stairs; the mission stays with the main controller. [Status and first numbers](docs/design/rl-stairs.md). The correction of the cup's path by a small policy, planned at first, has not been started.

The reasoning behind this design is in [control architecture](docs/design/control-architecture-options.md).

## How MATLAB and Simulink were used

| Product | Used for |
|---|---|
| Simulink | Top model with one referenced model per subsystem and interchangeable variants (controller D or W, true or estimated state), connected by typed buses |
| Simscape, Simscape Multibody | Robot imported from URDF (`smimport`), joints, foot contact, stairs |
| Stateflow | Mission chart |
| Model Predictive Control Toolbox | `mpcActiveSetSolver`, now the fallback behind our own faster solver for the foot forces |
| Robotics System Toolbox | `rigidBodyTree` for mass properties and gravity torques, and to check our own kinematics |
| MATLAB unit tests | Tests of metrics, control, perception, estimation, interfaces and plant (369 passing and 1 skipped on 29 December) |
| Simulink Agentic Toolkit, MATLAB MCP Server | Let the AI agent run MATLAB and inspect and check the models |
| Parallel Computing Toolbox | **[TO COME]** final randomised runs |

Three choices keep a model of this size manageable:

- **One definition of every interface.** All buses and rates come from [`defineInterfaces.m`](interfaces/defineInterfaces.m), and a test checks every model against them.
- **Models built by scripts.** The robot, controller, planning, perception, estimation and mission models are generated from MATLAB code, so changes can be reviewed as text.
- **Metrics separate from control.** Results are computed from logged true states by functions in [`+metrics`](+metrics) with their own unit tests. The controller cannot read the true state unless a run explicitly selects it.

## How generative AI was used

Claude Code (Anthropic) wrote the code, models, tests and documents. It worked directly in MATLAB: it generated models, ran simulations, read the logged signals and changed the design based on what it found.

**Who did what**

| Mauro | Claude Code |
|---|---|
| Goals, requirement levels, choice of robot and fun task | Proposals with trade-offs, then the implementation |
| Reviews of results and the decision log | Simulations, plots, diagnosis, tests, gate reports |
| Engineering ideas at key points | Turning them into code, testing them, and reporting when they did not help |

Ideas from Mauro that are in the controller include rejecting staircase models that contradict the standing feet, the order in which feet leave the top landing, penalising sudden changes in foot force, and treating joint limits as explicit constraints.

**Loops where AI found a problem, changed the design and measured the effect**

| Problem | What the AI did | Before | After |
|---|---|---|---|
| Descents passed every check, but a 3-D replay showed a shin inside a step | Wrote a [shin contact metric](+metrics/shinContact.m), withdrew the earlier results, turned the robot around for the descent and moved the footholds | 21 of 21 descents and 13 of 21 climbs touched | 0 of 42 |
| The cup jerked at foot impacts | Traced the peaks to a late feedforward and stepped references, and tested fixes on recorded motion before simulating them | Largest angle 83 to 101 deg | 22 to 37 deg after this pass |
| The trot descent rarely met the requirements | Compared eight saved flights and found that one foot left the top landing a step early | 3 of 8 pass | 40 of 40 pass |
| The MPC was slow | Used the structure of the problem, wrote a solver that works foot by foot and turned on compiler optimisation | 8.0 ms | 0.47 ms |
| Knees of standing legs reached their limit under pushes | Found that the position controller overrode the MPC, and taught both to respect the leg's length | 8 of 8 flights | 0 of 8 |
| One pushed climb kept falling | Repeated it from slightly shifted starts and found feet landing past the side edge of the stairs | 3 of 8 fall | 0 of 8 fall |
| Returned balls landed far from the aim point | Recomputed 24 returns with one input at a time set to its true value, found the spin estimate to blame, and replaced the spin network with a fit of the flight physics | 29 cm (median) | 13 cm |
| After the mission the robot misjudged its place at the table | Corrected it from the table's outline in the lidar | Ball predicted up to 93 mm off (seed 2) | 25 mm |
| Reward design for the learned legs | **[TO COME]** | | |

The first row is why every result here is tied to a metric: the simulation did not model contact between shins and stairs, so the numbers looked perfect until the agent drew the picture.

**The record.** A hook logs each agent tool call on the development computer to [`action-log.jsonl`](docs/ai-usage/action-log.jsonl). [`AI_USAGE.md`](docs/ai-usage/AI_USAGE.md) maps every component to the work that built it. On 20 December it covered 3,635 actions and 217 of 217 components; it will be regenerated for the submission. The work was organised by the ten roles in the [agent roster](docs/design/agent-roster.md). One main session took these roles in turn; they were not separate agents running at once. Planning discussions in the Claude app are not in the log; their outcomes are in the [decision log](docs/reference/decisions.md).

## Run it

**You need** MATLAB R2026a with the products listed above that are already in use, a C compiler supported by Simulink, and Git. It has been developed and run on Windows 11. The Agentic Toolkit is optional: setup warns and continues without it.

```matlab
setupProject                  % every session: paths and interface dictionary
fetchUnitreeDescriptions      % once: robot meshes, about 250 MB
setupProject                  % once more after the download, to add the meshes
runTests                      % unit, interface, smoke and plant tests, about 50 min
```

The first simulation compiles the models and takes several extra minutes. On our 8-core laptop a 10 s flight takes about 3 minutes. The mission up to the end of the descent takes almost half an hour, and longer with table tennis.

| To see | Run | Then |
|---|---|---|
| Full mission on estimated state | `missionRun(0, 'StateSource', 'EKF')` | `replayRun('mission')` |
| Climb with the cup, randomised seed 3 | `stairCupRun('up', 3)` | `replayRun('S17_up')` |
| Backward descent with the cup | `stairCupRun('downback', 3)` | `replayRun('S17_downback')` |
| The same climb on estimated state | `stairCupRun('up', 3, 'StateSource', 'EKF')` | `plotRun('S17_up')` |
| Keep-up | `keepUpRun(20)` | `plotRun('keepup')` |
| Returning ten launched balls | `returnRun(10, 'Seed', 1, 'StateSource', 'EKF')` | `replayRun('returns')` |

Each run is saved in `results/runs`. `replayRun` makes a 3-D video, `plotRun` plots the signals, and `openRun('list')` lists the saved runs.

**[TO COME]:** one command that regenerates every table and figure in this README.

## Repository structure

| Path | Contents |
|---|---|
| [`models/`](models) | Top model `b2z1_top.slx` and one folder per subsystem: plant, estimation, perception, mission, planning, control, rl |
| [`interfaces/`](interfaces) | Buses, enumerations, rates and the ports of every subsystem |
| [`params/`](params) | Parameters, run configuration and randomised scenarios |
| [`robot/`](robot) | Combined B2 and Z1 robot description |
| [`+metrics/`](+metrics) | Functions that compute the results |
| [`tests/`](tests) | Unit, interface, smoke and plant tests; `tests/walk` holds the full simulation runs |
| [`tools/`](tools) | Model generators, replay and plotting, offline studies, AI usage report |
| [`docs/design/`](docs/design) | Requirements, architecture, interface contracts, milestones |
| [`docs/gates/`](docs/gates) | Results and open problems at each stage |
| [`docs/reference/decisions.md`](docs/reference/decisions.md) | Every design decision, with the alternatives that were rejected |
| [`docs/ai-usage/`](docs/ai-usage) | AI usage record |

## Limitations

- **Simulation only.** Nothing has run on a real robot.
- **The grasp is simplified.** The cup attaches to the hand when the closed gripper is in the right place. The fingers do not touch it, and the pedestal has no collision. The robot notices an empty hand from its arm torques and tries again, up to three times; the simulated torques have no noise, so this would be harder on a real arm.
- **Table tennis has easy conditions.** The table's place and size are known, and the simulated paddle uses the same rubber model as the planner.
- **The water model is a single pendulum**, and the observer uses the same model, so real water would be harder to estimate.
- **Shins and stairs do not collide in the simulation.** Contact is measured afterwards from the saved motion. Swing-foot collisions with steps and arm contact are not measured yet. In some pushed descents a shin touches a step by up to 13 mm.
- **Late forces matter.** When the MPC's forces arrived 10 ms late, 4 of 6 pushed stair flights fell; at 2 ms none did. A real robot would need a fast onboard computer.
- **The scan range was reduced from 5 to 4 m** during the project. At 5 m, the two lidars covered only 85 % in 5 s.

## Credits

- **Robot descriptions** (geometry, meshes, inertias) of the B2 and Z1: Unitree Robotics, [unitree_ros](https://github.com/unitreerobotics/unitree_ros), BSD-3-Clause, commit `9f64f728`.
- **Leg rotor inertia and joint damping:** Unitree's B2 model in [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), commit `1eb6642e`.
- **Methods:** convex MPC for legged robots after Di Carlo et al. (2018); state estimation from IMU and leg kinematics after Bloesch et al. (2012).
- **Licence of this repository:** [BSD-3-Clause](LICENSE). The robot description in `robot/` keeps [Unitree's licence](robot/LICENSE-unitree.txt).
