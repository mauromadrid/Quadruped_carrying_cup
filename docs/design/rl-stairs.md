# Learned stair climbing (reinforcement learning)

Status 30 December 2026, evening: **in progress, not part of the mission, not committed.** This page is a summary of the reports in the thread "Teach stair climbing with reinforcement learning"; the numbers were not measured again for it. The mission uses controller W.

## Goal and limits

Teach the legs to climb the stairs with the cup and to walk backward down the same ones, and compare that with controller W for the submission. The network moves only the 12 leg joints. The arm keeps the cup controller of the mission, and scan, pick-up and table tennis stay with the existing controllers.

## Where it is

| What | Where |
|---|---|
| Training (`ppo.py`, `env.py`, `ppo_net.py`, `build.py`), test and video (`evalp.py`), networks and logs (`runs`) | `C:\Users\Mauro\b2z1-rl` on Mauro's laptop, outside the project and not in git |
| Copies of the four training files, 30 December, 11:17 UTC | Project files of the Claude project. `env.py` changes with every run; the world of the sixth run is `old\env_run6.py` on the laptop |
| Simulink controller with both networks | Scratch copies of the project on the laptop |

One training at a time: it uses all processor cores.

## How it works

- **Robot in MuJoCo 4.2.0**, built from `robot/b2z1.urdf`: 80.26 kg, same joint friction and motor limits. Given the same motor commands, its body is about 2 mm (walking) and 4 to 5 mm (stairs) away from Simscape after 0.3 s (median).
- **Training:** PPO in PyTorch 2.16.0 on the processor, 2048 robots at once, about 12,000 decisions per second, 20 to 60 minutes per run.
- **The network** runs 50 times per second. Inputs: body tilt, turn rate and speed, the command, joint angles and speeds, its last output, step heights around the feet. Outputs: 12 joint targets.
- **World:** steps from 0 to 19 cm, higher only after the robot manages the lower ones; half of the robots on long stairs of 30 steps. Friction, masses, step sizes, motor delay, pushes and position errors vary.
- **Reward:** forward speed, new steps reached and staying up; minus tilt speed, vertical speed, body acceleration, changes of the command, foot slip and torque; for the way down also shins touching a step. There is no water in the training: a calm body stands in for it, with 0.5 kg at the hand in two thirds of the robots.
- **In Simulink:** a controller of its own that uses the detected stairs, with one network for the climb and one for the way down. It takes over after the arm has unfolded. The cup follows the smoothed real body path, because the learned legs do not follow a planned one.

## Results in Simscape

With the cup, estimated state and sensor noise. The water may rise 20 mm.

| Test | Flights | Result |
|---|---|---|
| Climb, randomised stairs 1 to 8 (sixth run) | 8 | No fall, no spill, water at most 12.3 mm. On stairs 4 a rear foot first stopped at the last edge; passes with a stopping point 15 cm further on |
| Way down backward, stairs 0 to 3 (trained against shin contact) | 4 | No fall, no spill, water 8 to 11 mm. Shins 0 to 9 mm into a step edge (tolerance 5 mm), over it on two of the four |
| Scan, pick-up, climb and way down in one flight, stairs 0, 1 and 3 | 3 | No fall, no spill, water at most 17.0, 11.5 and 18.4 mm, each time at the first steps of the climb |

**Against controller W**, both with the cup:

| | Learned | W |
|---|---|---|
| Climb, two shifted starts, speed on the stairs | 0.20 m/s | 0.13 m/s |
| Same flights, highest water | 15.5 and 15.0 mm | 8.4 and 7.9 mm |
| Same flights, tilt speed (rms) | 14 to 15 deg/s | 12 deg/s |
| Climb, randomised stairs 1 to 3, highest water | 7.9 to 12.3 mm | 6.9 to 7.6 mm |
| Way down, stairs 0 to 3, highest water | at most 10.7 mm | at most 10.1 mm, shins clear |

So the learned climb is about 50 % faster and W keeps the water calmer. In the two flights from shifted starts the learned controller was still given the nominal stairs, not the detected ones. These are few flights.

Earlier flights with exactly known stairs and no sensor noise (water 7 to 13.5 mm) are not a fair comparison and should not be quoted.

## Found on the way

- **State estimate:** a lightly loaded front foot slid 3 cm on a step, the estimator took that for a turn of the robot, jumped 8 cm, and the cup spilled (27.6 mm). Fix: lightly loaded feet count less. On the recorded flight the wrong turn drops from 5.2 to 0.9 deg, and three recorded missions of W stay about the same.
- **Position errors have to be in the training.** Without them the policy fell in Simscape on estimated state.
- **Shins:** Simscape does not notice shins in the steps; MuJoCo does. Always check `metrics.shinContact`.
- **Mission at the top:** the chart waited forever for all four feet while one was just off the ground. The condition is changed, not flown yet.
- More weight on steadiness alone did not make the robot steadier (fifth run).

## MuJoCo or Simscape

MuJoCo predicts the body's motion on the stairs well (rms, with the cup's weight, 8 climbs and 4 ways down in Simscape):

| | MuJoCo | Simscape |
|---|---|---|
| Climb, tilt speed | 13 deg/s | 12.0 to 13.5 deg/s |
| Climb, acceleration | 1.3 m/s^2 | 1.1 to 1.3 m/s^2 |
| Way down, tilt speed | 12 deg/s | 10.6 to 11.7 deg/s |

It cannot show spills from the state estimate, the arm or a change of controller. So networks are judged in MuJoCo, and Simscape flies only the changed part.

## Not finished

- Eighth climbing run, with a penalty for feet pressed against the front of a step: 4 % of the time instead of 16 %, 96 of 96 reach the top in MuJoCo. Its flights in Simscape are running.
- Giving the legs back to W after the stairs: built, unit tests pass, not shown in a flight.
- Full mission with the learned legs: not flown to the end. Mauro stopped it on 30 December to save time; it runs once before the commit.
- Interface tests: 63 of 65, two models still carry the old version number. The full test suite has not been run.
- For the commit: rows in `docs/reference/decisions.md` (new controller choice, one new input of Control, IFACE 1.6, the estimator change) and Mauro's approval.
