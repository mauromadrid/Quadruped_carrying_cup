# A robot dog that carries a cup of water up the stairs

**It scans the stairs, picks up a cup of water, climbs, comes back down without spilling, and then plays table tennis. All in simulation, built in MATLAB and Simulink with an AI agent.**

![One full mission: scan, pick up the cup, climb, descend, put the cup back, play table tennis](docs/media/mission.gif)

*One uninterrupted mission, shortened. The dots are what the robot's two lidars see. The red lines are the stair edges it detected by itself.*

Entry by Mauro Madrid for the **MathWorks Global Student Challenge 2026**, project [Quadruped Robot with a Manipulator](https://mathworks.github.io/MATLAB-Simulink-Challenge-Project-Hub/projects/Quadruped%20Robot%20with%20a%20Manipulator/). The robot is a Unitree B2 with a Unitree Z1 arm.

**Video:** to come · **Status:** 1 January 2027, final runs done

## In one minute

- **21 of 21** final missions carried the cup up the stairs and back down without a fall or a spill, 20 of them under randomised conditions.
- **192 of 200** table tennis balls returned in 20 randomised runs, launched at 4 to 6 m/s.
- **No cheating:** in those tests the robot works from noisy simulated sensors, not from the simulator's exact state.
- **0.5 ms** to plan the forces of all four feet, 100 times per second.
- **AI did the building, a person did the steering:** Claude Code wrote the models, code and tests. Mauro set the goals, chose between designs, contributed ideas and reviewed the results.

## The problem

Robots with legs can go where wheels cannot. Give one an arm and it can also do something useful there, such as inspection, help at home, or search and rescue. The hard part is doing both at once: every footstep shakes the arm, and every arm movement shifts the robot's balance.

A cup of water shows how well that works. The water sloshes about three times per second, close to the rhythm of the robot's steps, and it spills when it rises 2 cm. The challenge asks for a scan of the surroundings, a stair climb, a climb with a cup of water, and one task of our own. We added the way down and chose table tennis.

## Results

| Task | Result | Runs |
|---|---|---|
| Scan the surroundings | 95 % of the ground within 4 m mapped in 5 seconds | 1 |
| **Pick up the cup, climb, come back down** | No fall and no spill in 21 of 21 | 21, 20 of them randomised |
| **Everything in one mission, with table tennis** | 19 of 21 complete. In the other two the robot missed the paddle on its stand, [fixed since](docs/results.md#paddle-pick-up-after-the-fix) | the same 21 |
| Get pushed sideways on the stairs, without the cup | Stays up in 21 of 21 (200 N climbing, 300 N descending) | 21 |
| **Return table tennis balls** | 192 of 200 at 4 to 6 m/s | 20 randomised |
| Return wide, fast and spinning balls | 15 of 20 | 2 randomised |

Bold: final runs, all with one frozen version, before the paddle fix. The full mission has not been run again since. The other rows were measured during development. "Randomised" means different friction, step sizes, cup weight, starting position and sensor noise in every run. The scan was measured with the exact robot state, all other rows with the estimated one.

[All results, with conditions and what does not work yet](docs/results.md)

## How it works

```mermaid
flowchart LR
    S["See<br/>lidars, cameras"] --> D["Decide<br/>mission in Stateflow"]
    D --> P["Plan<br/>footholds, body, cup, paddle"]
    P --> C["Control<br/>foot forces and joint torques"]
    C --> R["Robot<br/>Simscape Multibody"]
    R --> S
```

- **It finds the stairs itself.** The robot builds a height map from its lidars and fits a staircase to it. It never receives the true dimensions.
- **It plans its foot forces ahead.** A model predictive controller looks 0.3 s into the future. A second optimisation turns the plan into forces that respect friction and motor limits, 500 times per second.
- **It carries the cup like a waiter.** The arm tilts the cup into each movement instead of holding it level, so the water stays calm in it.
- **It goes down backward.** Its knees point backward, so facing down, the shins would hit the steps.
- **It predicts the ball.** A filter tracks the ball's flight and spin, and the planner picks the hit that needs the slowest swing.

[The full tour, with diagrams](docs/how-it-works.md)

**New: legs that learn.** Two neural networks, trained with reinforcement learning in the MuJoCo simulator, can take over the legs on the stairs. In the final runs in Simscape they carried the cup up and down without a fall or spill in 20 of 21 missions, and finished about 40 s sooner than the controller above. That speed comes from their faster gait: when our controller trots as well, it climbs just as fast and stays within its limits, while the learned legs keep the water calmer. [Training and results](docs/design/rl-stairs.md), [side by side](docs/analysis/controller-comparison.md)

## How MATLAB and Simulink were used

| Product | What it does here |
|---|---|
| **Simulink** | Connects the whole system. Each part is its own model, and controllers can be swapped |
| **Simscape Multibody** | Simulates the robot, its motors, and its contact with the ground and stairs |
| **Stateflow** | Runs the mission, from the scan to the last ball |
| **Model Predictive Control Toolbox** | Solver for the foot forces, now the backup for our own faster one |
| **Robotics System Toolbox** | Robot masses and gravity, and a check of our own kinematics |
| **MATLAB unit tests** | 390 passing tests on 1 January, from single formulas to the full robot model |
| **Simulink Agentic Toolkit, MATLAB MCP Server** | Let the AI agent run MATLAB and inspect the models |

**Worth opening:** the [predictive controller](models/control/srbdMpc.m) and its [fast solver](models/control/footForceQp.m), the [state estimator](models/estimation/ekfStep.m), the [stair detection](models/perception/stairFit.m), and the [paddle swing calculation](models/planning/strikeSolve.m).

## How generative AI was used

Claude Code worked directly in MATLAB. It built models, ran simulations, read the results, looked for the cause of each failure and tried again.

| Mauro | Claude Code |
|---|---|
| Goals, requirements, choice of robot and tasks | Design proposals and all the code |
| Engineering ideas, such as rejecting a detected staircase that contradicts where the feet stand | Building and testing those ideas, and saying when one did not help |
| Reviewing results and deciding what comes next | Simulations, diagnosis, tests and documentation |

**The best example: perfect results that were wrong.** The robot walked down the stairs without a fall in every test. Then the AI drew a 3-D replay and saw a shin passing through a step, which the simulation did not check. It withdrew the results, wrote a [test for shin contact](+metrics/shinContact.m), and turned the robot around to walk down backward. Flights with shin contact went from 34 of 42 to 0 of 42.

Three more problems it found and fixed:

| Problem | Before | After |
|---|---|---|
| Fast descents often broke a requirement | 3 of 8 passed | 40 of 40 passed |
| Planning the foot forces was slow | 8.0 ms | 0.5 ms |
| Returned balls landed far from the target | 29 cm away | 13 cm away |

[All the problems, and how the AI's work was logged](docs/ai-usage/ai-loops.md)

## Run it

You need MATLAB R2026a with the products above, a C compiler that Simulink supports, and Git. We use Windows 11.

```matlab
setupProject                            % every session
fetchUnitreeDescriptions                % once: robot meshes, about 250 MB
setupProject                            % once more, to add the meshes

returnRun(10, 'Seed', 1, 'StateSource', 'EKF')     % return ten balls
replayRun('returns')                               % make a 3-D video of it

missionRun(0, 'StateSource', 'EKF')     % the full mission; allow an hour
replayRun('mission')
```

The first run also compiles the models, which takes several minutes. `runTests` runs the tests in about 50 minutes. [More things to run](docs/running.md)

## Repository structure

| Folder | Contents |
|---|---|
| [`models/`](models) | Simulink models and their MATLAB code, one folder per part of the robot |
| [`interfaces/`](interfaces), [`params/`](params), [`robot/`](robot) | Signals between the parts, settings, and the robot description |
| [`+metrics/`](+metrics), [`tests/`](tests) | How results are measured, and the tests |
| [`tools/`](tools) | Model generators, 3-D replays and plots |
| [`docs/`](docs) | [Results](docs/results.md), [how it works](docs/how-it-works.md), [requirements](docs/design/requirements-and-metrics.md), [every design decision](docs/reference/decisions.md), [AI usage record](docs/ai-usage/AI_USAGE.md) |

## Limitations

- Everything is simulated. Nothing has run on a real robot.
- The cup attaches to the hand when the gripper closes in the right place. Finger contact is not simulated.
- The water is a simplified model, a swinging pendulum. The robot uses the same model to estimate it, which real water would make harder.
- The robot knows the size and place of the table in advance.

[The full list](docs/results.md#limitations)

## Credits

- **Robot descriptions** (geometry, meshes, inertias) of the B2 and Z1: Unitree Robotics, [unitree_ros](https://github.com/unitreerobotics/unitree_ros), BSD-3-Clause, commit `9f64f728`.
- **Leg rotor inertia and joint damping:** Unitree's B2 model in [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco), commit `1eb6642e`.
- **Methods:** convex MPC for legged robots after Di Carlo et al. (2018); state estimation from IMU and leg kinematics after Bloesch et al. (2012).
- **Licence of this repository:** [BSD-3-Clause](LICENSE). The robot description in `robot/` keeps [Unitree's licence](robot/LICENSE-unitree.txt).
