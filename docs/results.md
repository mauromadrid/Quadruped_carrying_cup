# Results in detail

The short version is in the [README](../README.md#results). This page has every test with its conditions, what does not work yet, and the limits of the simulation. Requirement levels: a "Must" has to be met, a "Should" is the stricter target ([requirements and metrics](design/requirements-and-metrics.md)).

![One full mission in six pictures](media/overview.jpg)

*One full mission on estimated state, 28 December. Orange and blue: points from the front and rear lidar. Red: the stair edges the robot detected.*

## Final runs

31 December 2026 and 1 January 2027, all with one frozen version (commit `66313d2`), on estimated state: every seed once, nothing repeated or left out. Seed 0 is the nominal case, seeds 1 to 20 are randomised. Every run: [missions](analysis/final-missions.csv), [table tennis](analysis/final-returns.csv).

**Full mission:** scan, pick up the cup, climb, come back down, put the cup back, take the paddle, return ten balls. Flown once with our main controller and once with the learned legs on the stairs.

| | Required | Main controller (W) | Learned legs (L) |
|---|---|---|---|
| **Cup up and down the stairs, no fall, no spill** | | **21 of 21** | **20 of 21** |
| **Whole mission passed** | | **19 of 21** | **17 of 21** |
| Falls / spills | 0 / 0 | 0 / 0 | 0 / 1 |
| Missions in which the robot missed the paddle | | 2 (seeds 16 and 19) | 3 (seeds 12, 13 and 18) |
| Balls returned, when it had the paddle | at least 70 % | 186 of 190 | 176 of 180 |
| Spill margin, lowest / median | above 0, target 0.5 | 0.75 / 0.79 | -0.51 / 0.78 |
| Every stair requirement met, up / down | all | 21 / 21 of 21 | 0 / 0 of 21 |
| Time per step, up / down (median) | | 2.1 / 3.6 s | 0.7 / 0.7 s |
| Mission done after | 300 s, target 180 s | 162 to 166 s | 119 to 123 s |
| Cup angle, RMS / largest, worst run | 5 / 15 deg, target 2 / 8 | 3.9 / 13.2 deg | 4.6 / 33 deg, without the spilled run |
| Closest foot to the edge of a step, worst run | at least 4 cm | 5.4 cm | 0.0 cm |
| Largest joint speed on the stairs, worst run | 100 % of rated | 86 % | 135 % |
| Largest jump of the torque at a change of task | at most 20 % | 27 % | 41 % |

- **The paddle was the weak spot.** In 5 of 42 missions the hand stopped 32 to 41 mm from the handle, and the simulated grasp allows 30 mm. By then the robot's estimate of where it stands has drifted by 2 to 3 cm and turned by 1 to 2.5 degrees, so it reached beside the handle while believing that its hand was exactly in place. It did not notice the miss, and no ball was launched. [Fixed since](#paddle-pick-up-after-the-fix), but the table above is from before the fix.
- **The learned legs spilled once** (seed 9): a rear foot landed on the very edge of the top step at the start of the descent and slid off. The robot did not fall and finished the mission.

### Paddle pick-up after the fix

The robot now takes the paddle the way it takes the cup: the wrist camera finds the handle, the arm torques tell whether the paddle is in the hand, and an empty hand tries again, up to three times. Only the pick-up was simulated again (1 January, estimated state), starting where the recorded missions had left the robot, with the same error in its position estimate. The full missions were not repeated.

| Pick-up only | Runs | Result |
|---|---|---|
| The 5 positions where the hand had missed | 5 | 5 of 5 on the first try, hand 0.9 to 2.4 mm from the handle (before: 32 to 41 mm) |
| 3 other positions with a large position error | 3 | 3 of 3 on the first try, 1.4 to 2.7 mm |
| The handle slips out of the hand once | 1 | Noticed, taken on the second try |
| The handle slips out every time | 1 | Gives up after three tries and stays standing. Flown before the last correction |

That correction came from these runs: in one of the eight positions (learned legs, seed 16) the camera first measured while the arm was still moving, and the robot needed a second try. It now waits until the hand is still; the eight positions and the single slip were flown again with it. On the recordings of all 42 missions the torque check is right every time: 37 with the paddle, 5 with an empty hand. Starting positions: [paddle-starts.csv](analysis/paddle-starts.csv).

**Table tennis alone,** standing, ten balls per run at 4 to 6 m/s, seeds 1 to 20: **192 of 200 returned** (required 70 %, target 85 %), at least 8 of 10 in every run. The ball's position 100 ms ahead was predicted to 41 mm or better (required 50 mm, target 20 mm), and the feet slipped at most 17 mm (allowed 20 mm).

"Randomised" means a different friction (0.4 to 0.9), step sizes (±1 cm rise, ±2 cm depth), payload (±20 %) and start position for each numbered seed, so every run can be repeated. Spill margin is 1 when the water is calm and 0 when it reaches the rim.

## Main controller against the learned legs

With the cup the main controller crawls, and the learned legs cross the stairs in about a third of its time or less. That advantage comes from the gait: with its own trot, the main controller climbed the same stairs in 4.6 s, the learned legs in 5.3 s (three seeds). At that pace the learned legs keep the water calmer and need about 20 % less torque squared, but they step close to the edges and turn joints faster than rated. [Gait, forces, torques and limits of both](analysis/controller-comparison.md)

A simple third controller, planned as a baseline, was dropped: it climbed in earlier versions but always fell on the way down.

## Measurements during development

These were measured while the controller was being developed, each with the version of its date. "True state" means the controller received the simulator's exact robot state; "estimated" means it used our state estimator on noisy sensors. All of them are from before the water damping was fixed on 31 December. The learned legs have [their own results](how-it-works.md#learned-legs-on-the-stairs).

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

The 20 December rows and the 21 missions of 27 December are the 20 randomised seeds plus one nominal run. That mission was improved using ten of its 21 seeds; the other eleven were only flown.

## What does not pass yet

- **The full mission with the corrected paddle pick-up** has not been flown. The pick-up alone works (see above).
- **Changes of task are not smooth enough:** the joint torque jumps by up to 27 % of the motor limit, and 20 % is allowed.
- **The cup angle** meets its requirement but not its stricter target.
- **The learned legs** miss the stair requirements in every run: feet too close to the edges, joints too fast. They also tilt the cup further than allowed.
- **Not built:** scanning again when the map is poor, and slowing down when the cup is at risk.
- **Strong pushes on the stairs** still cause falls (300 N climbing, 400 N descending). In one pushed climb (seed 1, 200 N) a knee reaches its limit.

Sources: [gate reports](gates/) and [decision log](reference/decisions.md).

## Limitations

- **Simulation only.** Nothing has run on a real robot.
- **The grasp is simplified.** The cup attaches to the hand when the closed gripper is in the right place. The fingers do not touch it, and the pedestal has no collision. The paddle attaches in the same way. The robot notices an empty hand from its arm torques and tries again, up to three times; the simulated torques have no noise and the wrist camera is mounted exactly where the robot thinks it is, so both would be harder on a real arm.
- **Table tennis has easy conditions.** The table's place and size are known, and the simulated paddle uses the same rubber model as the planner.
- **The water model is a single pendulum**, and the observer uses the same model, so real water would be harder to estimate.
- **Shins and stairs do not collide in the simulation.** Contact is measured afterwards from the saved motion. Swing-foot collisions with steps and arm contact are not measured yet. In some pushed descents a shin touches a step by up to 13 mm.
- **Late forces matter.** When the MPC's forces arrived 10 ms late, 4 of 6 pushed stair flights fell; at 2 ms none did. A real robot would need a fast onboard computer.
- **The scan range was reduced from 5 to 4 m** during the project. At 5 m, the two lidars covered only 85 % in 5 s.
