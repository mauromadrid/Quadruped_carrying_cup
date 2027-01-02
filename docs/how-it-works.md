# How it works

A tour of the system, one part at a time. The [README](../README.md#how-it-works) has the short version, and the reasoning behind the design is in [control architecture](design/control-architecture-options.md).

```mermaid
flowchart LR
    M["Mission<br/>Stateflow, 50 Hz"] --> PL
    PE["Perception<br/>map, stairs, cup, ball<br/>10 to 100 Hz"] --> PL["Planning<br/>footholds, body, cup path<br/>50 Hz"]
    PE --> M
    PL --> C["Control W<br/>MPC 100 Hz, force QP 500 Hz"]
    C --> P["Robot and world<br/>Simscape Multibody"]
    P -->|"lidars, cameras"| PE
    P -->|"IMU, joints, feet"| E["State estimation<br/>EKF, 500 Hz"]
    E --> C
    E --> PL
    E --> PE
    E --> M
```

## Robot and world

The B2 and Z1 descriptions are combined into one model of 80.3 kg with torque and speed limits, rotor inertia and joint friction. The world has contact with friction, stairs, and a cup whose water is a pendulum tuned to the first slosh mode.

## Scan and perception

Two lidars, front and rear, build a height map with 5 cm cells while the body turns ±20 degrees. A staircase model is fitted to the map. The planner never sees the true stairs, and it rejects a staircase model that disagrees with where the robot's feet are standing.

## Walking

The planner picks each foothold from the measured stairs. A model predictive controller (MPC) then plans the foot forces over the next 0.3 s, and a quadratic program (QP) turns them into forces that respect friction and motor torque every 2 ms. The robot can crawl, moving one leg at a time, or trot. It goes down the stairs **backward**, because its knees point backward and its shins would hit the steps if it faced down.

## The cup

A waiter tilts a tray into the turn instead of holding it level. The robot does the same: the planner tilts the cup to line up with gravity plus the planned acceleration. The hand also moves to damp the water's estimated motion. No sensor sees the water, so an observer estimates it from an IMU at the cup. Until 31 December this damping hardly worked, for two reasons: jolts at the hand corrupted the simulated accelerometer, and the observer ignored a cup that the robot had picked up itself. With both fixed, the water rose 4.7 instead of 9.6 mm in a repeated mission (seed 0).

## Table tennis

A model of a stereo camera on the body reports noisy, delayed ball positions. A Kalman filter predicts the ball's flight, a fit of the flight physics to all camera points estimates its spin, and the planner chooses the paddle angle and speed that send it back up over the same point. For balls from a launcher the filter also follows the bounce on the table, and the planner picks where, when and at which angle to hit so that the slowest swing sends the ball to the far half. How the ball leaves the rubber comes from a small network trained on 622 measured hits. The arm swings in joint space, because with the hand held at a fixed angle it is too slow.

## Mission

The Stateflow chart today:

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

After the descent the robot puts the cup back on its pedestal, picks up the paddle in the same way as the cup (wrist camera, a check from the arm torques, up to three tries), turns to the table and returns ten balls. It finds the table's outline in its lidar points and corrects its own position with it.

**Planned:** scanning again when the map is poor, and slowing down when the cup is close to spilling.

## Learned legs on the stairs

Two networks trained in MuJoCo, one for the climb and one for the way down, move the leg joints on the stairs. The arm keeps the cup controller, and the main controller takes the legs back after the stairs. This is a selectable controller (`L`); the mission uses the main controller (`W`) by default.

With the cup, 20 mm of water rise would spill. Each MuJoCo test is 48 runs with varied stairs, friction, masses and motors:

| Test in MuJoCo, 0.4 m/s | Falls | Spills | Largest water rise |
|---|---|---|---|
| Climb | 0 | 0 | 5.6 mm |
| Way down, backward | 0 | 0 | 6.4 mm |
| Climb with a 200 N side push | 0 | 7 | over 20 mm |
| Way down with the same push | 0 | 0 | 15.4 mm |

In Simscape, the final runs flew the full mission with both controllers on the same 21 seeds. With the learned legs the cup came up and down without a fall or spill in 20 of 21, with the main controller in 21 of 21. The learned legs finish after about 123 s instead of 166 s ([final runs](results.md#final-runs)).

With the cup the main controller climbs at 0.13 m/s, because it crawls. At a trot it climbs as fast as the learned legs, with less calm water but within all its limits ([comparison](analysis/controller-comparison.md#the-same-climb-at-the-same-pace)). [Training and all numbers](design/rl-stairs.md). The correction of the cup's path by a small policy, planned at first, was dropped.

## Keeping a model of this size manageable

- **One definition of every interface.** All buses and rates come from [`defineInterfaces.m`](../interfaces/defineInterfaces.m), and a test checks every model against them.
- **Models built by scripts.** The robot, controller, planning, perception, estimation and mission models are generated from MATLAB code, so changes can be reviewed as text.
- **Metrics separate from control.** Results are computed from logged true states by functions in [`+metrics`](../+metrics) with their own unit tests. The controller cannot read the true state unless a run explicitly selects it.
