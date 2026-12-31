# Results in detail

The short version is in the [README](../README.md#results). This page has every test with its conditions, what does not work yet, and the limits of the simulation. Requirement levels: a "Must" has to be met, a "Should" is the stricter target ([requirements and metrics](design/requirements-and-metrics.md)).

![One full mission in six pictures](media/overview.jpg)

*One full mission on estimated state, 28 December. Orange and blue: points from the front and rear lidar. Red: the stair edges the robot detected.*

## Measurements

These were measured while the controller was being developed, each with the version of its date. The final runs will repeat them with one frozen version. "True state" means the controller received the simulator's exact robot state; "estimated" means it used our state estimator on noisy sensors.

All of them are from before the water damping was fixed on 31 December. Since then the mission has been flown again on seed 0 only, with a spill margin of 0.77. The learned legs have [their own results](how-it-works.md#learned-legs-on-the-stairs).

| Test | Runs | State | Result | Date |
|---|---|---|---|---|
| 360-degree scan, flat ground | 1 | True | 95.4 % of the 0.5 to 4 m ring, 93.5 % close to the robot, 5.0 s | 12 Dec |
| Stair height map | 1 | True | 0.4 mm RMS error (Must: 3 cm) | 12 Dec |
| Keep-up, standing | 1 | True | 34 hits; ball position known to 5.5 mm or better 100 ms before each hit (57 hits in 30 s with a later version) | 13 Dec |
| Climb with the cup, crawl | 21 | True | 21 arrive, no spill; spill margin 0.43 to 0.61 | 20 Dec |
| Descend with the cup, crawl | 21 | True | 21 arrive, no spill; spill margin 0.46 to 0.73 | 20 Dec |
| Descend at a trot, no cup | 40 | True | 40 meet every stair Must; about 0.6 s per step | 22 Dec |
| Trot with the cup over hidden boards, 2 to 6 cm | 16 | Estimated | 16 without a spill; spill margin 0.55 to 0.71 | 24 Dec |
| Sideways pushes on the stairs at a trot, 200 N up and 300 N down | 21 | Estimated | 21 stay up, 19 meet every stair Must | 26 Dec |
| **Mission: scan, pick up, climb, descend with the cup** | 21 | Estimated | 21 succeed and meet every stair Must; spill margin 0.38 to 0.53; 88 to 92 s | 27 Dec |
| The same on seeds 21 to 24, never used for tuning | 4 | Estimated | 4 succeed | 27 Dec |
| Table tennis, standing, launcher 4 to 6 m/s | 20 | Estimated | 200 of 200 balls returned | 28 Dec |
| Table tennis, wide, fast (4 to 8 m/s) and spinning balls | 2 | Estimated | 15 of 20 balls returned, landing 13 cm (median) from the aim point, no fall | 29 Dec |
| **Full mission with table tennis** | 2 | Estimated | 2 succeed, 10 of 10 balls each; predicted ball position at most 25 mm off (Must: 50) | 29 Dec |
| The same with the committed version | 1 | Estimated | Succeeds, 10 of 10 balls | 29 Dec |

Spill margin is 1 when the water is calm and 0 when it reaches the rim (Must: above 0, Should: at least 0.5). The 20 December rows and the 21 missions of 27 December are the 20 randomised seeds plus one nominal run. That mission was improved using ten of its 21 seeds; the other eleven were only flown.

"Randomised" means a different friction (0.4 to 0.9), step sizes (±1 cm rise, ±2 cm depth), payload (±20 %) and start position for each numbered seed, so every run can be repeated.

## What does not pass yet

In the 21 missions of 27 December, 9 runs reach the Should level for the spill margin. The cup angle meets its Must level but not its Should level (2 / 8 deg RMS / largest). In one pushed climb (seed 1) a knee still reaches its limit, and stronger pushes on the stairs still cause falls. The simple baseline controller climbed the stairs in earlier versions but always fell on the way down, and it currently falls at the crawl. Sources: [gate reports](gates/) and [decision log](reference/decisions.md).

## Controller comparison [TO COME]

Three controllers on the same 20 seeds, on estimated state: **D** (simple baseline), **W** (our main controller) and **L** (learned legs on the stairs). The table will report stair and cup success, spill margin, water motion, foot slip, peak torque, time per step and computing time. The baseline needs a repair first.

## Limitations

- **Simulation only.** Nothing has run on a real robot.
- **The grasp is simplified.** The cup attaches to the hand when the closed gripper is in the right place. The fingers do not touch it, and the pedestal has no collision. The robot notices an empty hand from its arm torques and tries again, up to three times; the simulated torques have no noise, so this would be harder on a real arm.
- **Table tennis has easy conditions.** The table's place and size are known, and the simulated paddle uses the same rubber model as the planner.
- **The water model is a single pendulum**, and the observer uses the same model, so real water would be harder to estimate.
- **Shins and stairs do not collide in the simulation.** Contact is measured afterwards from the saved motion. Swing-foot collisions with steps and arm contact are not measured yet. In some pushed descents a shin touches a step by up to 13 mm.
- **Late forces matter.** When the MPC's forces arrived 10 ms late, 4 of 6 pushed stair flights fell; at 2 ms none did. A real robot would need a fast onboard computer.
- **The scan range was reduced from 5 to 4 m** during the project. At 5 m, the two lidars covered only 85 % in 5 s.
