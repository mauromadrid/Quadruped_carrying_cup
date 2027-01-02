# Learned stair climbing (reinforcement learning)

Status 1 January 2027: controller choice `L`, selectable, in the repository. The mission's default stays controller W. `missionRun(seed, 'StateSource', 'EKF', 'Controller', 'L')` flies the mission with the learned legs on the stairs.

## Goal and limits

Teach the legs to climb the stairs with the cup and to walk backward down the same ones, and compare that with controller W for the submission. The network moves only the 12 leg joints. The arm keeps the cup controller of the mission, and scan, pick-up and table tennis stay with the existing controllers.

## Where it is

| What | Where |
|---|---|
| Training (`ppo.py`, `env.py`, `ppo_net.py`, `build.py`), test and video (`evalp.py`), export to MATLAB (`export.py`, `par.py`) | `tools/rl` |
| Test with moving arm, cup and water in MuJoCo (`cupsim.py`, `buildCupArm.m`) | `tools/rl`, `tools/rl/cup` |
| Networks in use: climb (`up.pt`, eighth climbing run), way down (`down.pt`, seventh run) | `tools/rl/runs`, exported to `models/rl/stairPolicy.mat` and `stairPolicyDown.mat` |
| Controller: legs, cup path, parameters | `models/control/rlLegs.m`, `rlCup.m`, `rlLegsParams.m`, model `control_L.slx` |
| Older networks and logs | `C:\Users\Mauro\b2z1-rl` on Mauro's laptop |

Python 3.12 with mujoco 4.2.0, PyTorch (processor), numpy, scipy. From `tools/rl`:

```
BACK=1 VLO=.25 VHI=.6 SHIN=4 STEADY=8 ENT=.002 python ppo.py NAME 1.0 runs/down.pt    # train on for one hour (way down)
WALL=1 SLIP=.3 STEADY=5 ENT=.002 python ppo.py NAME 1.0 runs/up.pt                     # climb
BACK=0 V=.4 python cupsim.py runs/up.pt                                              # 48 climbs with the cup, about a minute
python export.py runs/up.pt ../../models/rl/stairPolicy.mat; python par.py runs/up.pt ../../models/rl/stairPolicy.mat
```

`buildCupArm` (MATLAB, once per clone) compiles the cup library for `cupsim.py`. One training at a time: it uses all processor cores.

## How it works

- **Robot in MuJoCo 4.2.0**, built from `robot/b2z1.urdf`: 80.26 kg, same joint friction and motor limits. Given the same motor commands, its body is about 2 mm (walking) and 4 to 5 mm (stairs) away from Simscape after 0.3 s (median).
- **Training:** PPO in PyTorch 2.16.0 on the processor, 2048 robots at once, about 12,000 decisions per second, 20 to 60 minutes per run.
- **The network** runs 50 times per second. Inputs: body tilt, turn rate and speed, the command, joint angles and speeds, its last output, step heights around the feet. Outputs: 12 joint targets.
- **World:** steps from 0 to 19 cm, higher only after the robot manages the lower ones; half of the robots on long stairs of 30 steps. Friction, masses, step sizes, motor delay, pushes and position errors vary.
- **Command:** 0.4 m/s in both directions, slower over the last stretch; the robot stops 15 cm behind the goal so that no foot stays on the last edge.
- **Reward:** forward speed, new steps reached and staying up; minus tilt speed, vertical speed, body acceleration, changes of the command, foot slip and torque; for the climb also feet pressed against the front of a step, for the way down shins touching one. There is no water in the training: a calm body stands in for it, with 0.5 kg at the hand in two thirds of the robots.
- **In Simulink:** a controller of its own that uses the detected stairs, with one network for the climb and one for the way down. It takes over after the arm has unfolded. The cup follows the smoothed real body path, because the learned legs do not follow a planned one.

## Results

With the cup, estimated state and sensor noise. The water may rise 20 mm.

**MuJoCo, 48 robots each**, stairs, friction, masses and motors varied, the state filter's recorded errors:

| | Speed | On top / at the bottom | Spilled | Water, median / worst |
|---|---|---|---|---|
| Climb | 0.4 m/s | 48 | 0 | 3.1 / 5.6 mm |
| Way down backward | 0.4 m/s | 48 | 0 | 2.3 / 6.4 mm |
| Way down, too fast | 0.5 m/s | 48 | 2 | 6.4 / over 20 mm |
| Climb, friction 0.3 / risers of 19 cm | 0.4 m/s | 48 each | 0 | 3.2 / 4.1 and 3.6 / 6.7 mm |
| Way down, friction 0.3 / risers of 19 cm | 0.4 m/s | 48 each | 0 | 2.9 / 8.0 and 2.5 / 3.8 mm |
| Climb, side push of 200 N for 0.2 s | 0.4 m/s | 48 | 7 | 14.5 / over 20 mm |
| Way down, the same push | 0.4 m/s | 48 | 0 | 13.9 / 15.4 mm |

**Simscape**, single flights to confirm, all without a fall or spill:

| Test | Result |
|---|---|
| Climb seed 2, 0.2 m/s, sixth network, before and after the accelerometer fix | 12.3 and 3.3 mm |
| Climb seed 2, 0.4 m/s, network in use | 3.6 mm (MuJoCo 3.1), stops at 3.19 m (MuJoCo 3.17) |
| From the top landing: down, hand-over to controller W, back to the pedestal, cup being put down (seed 0, fifth way-down network, 0.2 m/s, before the fix) | 17.9 mm at the hand-over |
| The same after the fix, sixth network, 0.3 m/s | 2.6 mm |
| The same with the network in use, 0.4 m/s, seeds 0, 1 and 2, after the correction of the hand-over below | 3.3, 6.1 and 2.2 mm |
| Full mission, seed 0: scan, pick-up, stairs, put-down, table tennis (10 of 10 balls), done after 120 s; controller W 165 s | 11.8 mm |
| The same up to the put-down, with the cup estimate also active for a cup that was picked up | 4.1 mm; controller W 4.7 mm |
| Controller W, climb seed 1, before and after the fix | 7.6 and 3.6 mm |
| Controller W, climb seed 2 (the learned legs: 3.6 mm) | 3.5 mm |

**Final runs, full mission on seeds 0 to 20** (1 January 2027, commit `66313d2`): cup up and down without a fall or spill in 20 of 21, no fall, whole mission passed in 17 of 21 (controller W: 21 and 19). Seed 9 spilled: on friction 0.405 the rear right foot landed on the very edge of the top step at the start of the descent and slid off. Seeds 12, 13 and 18 missed the paddle, which has nothing to do with the legs on the stairs. No run meets every stair requirement: feet as close as 0.0 cm to an edge, joint speed up to 135 % of rated. [All numbers](../results.md#final-runs)

**Earlier flights at 0.2 m/s, before the accelerometer fix** (older networks): climb seeds 1 to 8 at most 12.3 mm; way down seeds 0 to 3 at most 10.7 mm, shins 0 to 9 mm into a step edge; scan, pick-up, climb and way down in one flight, seeds 0, 1 and 3, 17.0, 11.5 and 18.4 mm.

**Against controller W:** with the cup W crawls up at 0.13 m/s, the learned legs climb at 0.4 m/s. With the fixed accelerometer both keep the water equally calm on the same climb (seed 2: 3.5 and 3.6 mm). The speed comes from the gait: with its own trot W climbs with the cup slightly faster than the learned legs (4.6 against 5.3 s on the stairs, seeds 0 to 2) and keeps every stair requirement, but the water rises about twice as high (7 to 8 mm). Gait, foot forces, joint torques and their limits on three seeds each way: [controller comparison](../analysis/controller-comparison.md). The learned climb turns the calf joints up to 15 % faster than their rated speed, steps close to the edges and loads the rear right foot most; the training has no speed limit.

## Found on the way

- **State estimate:** a lightly loaded front foot slid 3 cm on a step, the estimator took that for a turn of the robot, jumped 8 cm, and the cup spilled (27.6 mm). Fix (`E.foot_rw_light`): lightly loaded feet count less. On the recorded flight the wrong turn drops from 5.2 to 0.9 deg, and three recorded missions of W stay about the same.
- **Water damping of the arm hardly worked, for every controller.** The arm moves the cup against the estimated swing of the water. The simulated cup accelerometer gave one value every 2 ms, jolts of the hand between the samples corrupted it, and the estimated swing had little to do with the true one (correlation about 0; 0.4 in a flight of W). With the mean over each sample it is 0.94 to 0.99. Found because MuJoCo gave 3 mm of water rise where Simscape gave 8 to 12.
- **Hand-over to controller W:** W's step function runs along while the learned legs walk, and kept the foot positions of its own last stance. At the switch it started from those: one leg aimed 0.76 rad off, two legs taken as unloaded, a fall 1.3 s later (seed 0; an earlier flight with 0.48 rad just held). Its memory is now started anew until the switch (`buildControlW`).
- **Put-down:** the arm kept following the walking cup path of the learned legs, and the mission waited forever with the cup in the hand. After the hand-over the cup now moves over to the planner's path within 3 s; the walk back to the pedestal gets calmer too (14 to 4 mm).
- **Water damping in the mission, every controller:** the cup estimate was active only when a test started with the cup in the hand, never after a pick-up. Found because the same climb gave 11.8 mm in the mission and 3 to 6 mm in MuJoCo.
- **Position errors have to be in the training.** Without them the policy fell in Simscape on estimated state.
- **Shins:** Simscape does not notice shins in the steps; MuJoCo does. Always check `metrics.shinContact`.
- **Mission at the top:** the chart waited forever for all four feet while one was just off the ground. With the learned legs three feet and standing still are enough.
- More weight on steadiness alone did not make the robot steadier (fifth run).

## MuJoCo or Simscape

MuJoCo predicts the body's motion on the stairs well (rms, with the cup's weight, 8 climbs and 4 ways down in Simscape):

| | MuJoCo | Simscape |
|---|---|---|
| Climb, tilt speed | 13 deg/s | 12.0 to 13.5 deg/s |
| Climb, acceleration | 1.3 m/s^2 | 1.1 to 1.3 m/s^2 |
| Way down, tilt speed | 12 deg/s | 10.6 to 11.7 deg/s |

**With the cup** (`cupsim.py`): the project's own arm controller, cup path and water model, compiled from MATLAB, run in MuJoCo with the moving arm. The errors of the state filter are replayed from eight Simscape flights, not caused by the motion. Without water damping, which is what Simscape had in effect before the fix, MuJoCo gave 14 mm (median of 48) and Simscape 8 to 12 mm, with the peaks at the same places on the stairs. With damping: 3.8 against 3.3 mm.

MuJoCo has no controller W, so it cannot show the hand-over, the scan or the mission's logic. Networks are judged in MuJoCo, and Simscape flies only a changed part once.

## Not finished

- Climb: joint speed limit in the training, distance to the step edges, even load left and right.
- Gait and force comparison with controller W on more than three seeds and on slippery stairs.
- A 200 N side push on the climb spills the cup in 7 of 48 (no falls). Two more hours of training with stronger pushes gave 1 and 5 of 48, but single spills without a push and rougher climbs, so they were not adopted. The push gives the body about 0.5 m/s in 0.2 s, which by itself swings the water by roughly 14 to 17 mm; the arm would have to absorb it, not the legs.
- `cupsim.py` replays the errors of the state filter; it cannot show an error that the motion itself causes, such as the sliding foot above.
