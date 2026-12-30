# Table tennis: harder balls and spin

Status 2026-12-30: finished and committed (`68e5d3f`). The sections below are the working record in order of time; later ones replace earlier ones.

**In use now**

| Part | Version |
|---|---|
| Place at the table | 1.25 m from the near edge, corrected with the lidar (`tableFix`) |
| Reach | Wide stance and body shift. All side steps are off |
| Spin | Fit of the flight physics to all camera points (`spinFit`). The network (`spinNet`) is off (`fit.net`) |
| Rubber | Network trained on measured hits (`paddleBounce`), in the plant and in the planner |
| Hit | Grid over hit point, three flight times and five hand angles, by the fastest joint |
| Aim | Any point on the far half (`aim_point`, IFACE 1.5) |

**Results, estimated state:** wide, fast, spinning balls 15 of 20, landing 13 cm (median) from the aim point; easy balls 10 of 10.

**Decided on 30 December: no further work.** The misses are mostly fast balls that pass less than 40 cm left of the robot's middle, where the arm has no time. Offline, of 76 hard balls: 53 returned today; 53 with a side step as fast as floor friction allows (40 cm in 0.52 s); 64 only with an almost instant step. Facing the table sideways: 54 against 50, with realistic grip. Standing 10 or 20 cm further right: 51. A ready pose with a more bent elbow: 57, and 52 instead of 50 on 77 new balls; not adopted.

## Order

1. Wide, angled and faster balls: wide stance, fast body shift (`returnLean`, `readyStance`), then side steps.
2. Spin in the plant: Magnus force, spin in the table and paddle bounce.
3. Spin estimate from the ball's path: least-squares fit, spin as extra states of the ball filter, and a trained network; compared on the same balls.
4. Paddle angle and speed from the estimated spin.

## Published values

- Flight: dv/dt = g - kd |v| v + km (w x v). Tebbe et al. 2019 (arXiv 1905.07967): C_D 0.4, C_M 0.6, air 1.29 kg/m^3, which gives km = 0.0036. Another paper (arXiv 2608.08157) uses 3.0e-6 kg, which gives 0.0011. Constant coefficients are an approximation: they depend on speed and spin (arXiv 2606.28805).
- Very high spin: over 100 turns per second (Tebbe et al.).
- Closest work, Spot with an arm (Nguyen et al. 2025, arXiv 2510.08754): feet fixed during the swing, a hit plane 0.5 m ahead, spins up to 280 rad/s. Spin from 30 detections, a least-squares fit plus a network trained on 650 paths. Balls returned: 27 % without a spin estimate, 52 % with the fit, 75 % with the network.

## Arm reach without steps (offline map, 2026-12-28)

From one place the arm returns lines in a band about 0.75 m wide at 4 to 6 m/s and about 0.3 m wide at 8 m/s. No waiting pose of the arm covers both sides. Time from launch to hit: 0.7 to 1.25 s at 4 to 5 m/s, 0.5 to 0.65 s at 6 to 8 m/s, 0.4 s at 10 m/s.

## Wide balls: what worked

True state, controller W, seed 1, 10 balls each.

| Balls | Method | Returned | Largest roll |
|---|---|---|---|
| +-0.45 m, nozzle +-0.5 m | wide stance and body shift | 9 of 10 (EKF, seed 2: 9 of 10) | 1.2 deg |
| +-0.75 m, 4 to 5 m/s | wide stance and body shift | 7 of 10 | 0.9 deg |
| +-0.75 m, 4 to 5 m/s | side steps, version 1 | fell on ball 3 | 26.6 deg |
| +-0.75 m, 4 to 5 m/s | side steps, slower way back | 5 of 10 | 11.4 deg |
| +-0.75 m, 4 to 5 m/s | side steps, shorter and earlier | 3 of 10 | 12.5 deg |

The side steps (`returnSide`, `stepMove`) are switched off (`step_t0` 9). A trot step of 0.2 to 0.4 m is still moving at 0.3 to 0.6 m/s at the hit; the base is up to 10 cm and the paddle 3 to 13 cm off. Standing still the paddle is within 1 cm. The offline rally does not model this lag.

## Faster balls (offline)

At 6 to 8 m/s 8 of 24 balls are returned. A shorter swing (0.30 to 0.35 s) made it worse (3 to 5 of 24). A search over waiting poses gives 11 instead of 9 of 28 balls within the joint speed limits.

## Spin

- Plant: `plantBall` with ten states, Magnus force (`ballFlightSpin`), bounce with friction and grip on table and paddle (`ballBounceSpin`, table mu 0.25 and grip 0.4, rubber mu 0.6 and grip 0.6; the rubber values are assumed, not measured). `params.ball.spin_on` 0 goes back to the constant tangential factor e_t.
- Estimate: `spinNet`, 181 inputs (last 45 camera points in the table's frame, which were seen, time since the first), 256 and 128 units, output: spin before and after the bounce on the table. Trained on 200000 simulated paths, camera noise and 5 % lost frames included, drag, Magnus factor, friction and restitution varied by 5, 10, 12 and 1.5 % (`tools/tennis/spinnet_train.py`). Held from 0.25 m before the near table edge on: with later points the output ran to its limit.
- Error 0.25 s before the hit, rms in rad/s about the axes corkscrew / top-back / side, spin at launch:

| Method | corkscrew | top / back | side |
|---|---|---|---|
| no estimate | 29 | 90 | 87 |
| least-squares fit of the physics | 25 | 47 | 40 |
| network | 29 | 26 | 43 |
| network that also gets the fit | 26 | 24 | 37 |

  These numbers are from 1500 balls and the first network (60000 paths, trained for this one time). The network in use works at any time from 0.45 to 0.08 s before the hit and reaches 28 / 26 / 40, for the spin after the bounce 16 / 25 / 40. All of it is on simulated paths; there is no real ball in the data.
- Strike: `strikeSolve` finds blade normal and speed by iteration with the spin the ball has and the spin it leaves with. 100 rad/s of topspin or backspin turns the blade by about 10 deg.
- Offline rally, spin up to 50 / 150 / 150 rad/s, lines +-0.2 m, 4 to 5.5 m/s, 60 balls, the same for each row: 39 returned when the robot ignores the spin, 51 with the network's estimate, 51 with the true spin. Without the spin 9 balls land beside the table.
- Full simulation, controller W, spin up to 50 / 150 / 150 rad/s, lines +-0.2 m, 4 to 5.5 m/s: 7 of 10 returned on the true state (seed 1), 8 of 10 on the estimated state (seed 2). No fall, foot slip 5.0 and 7.0 mm, ball position 100 ms before the hit at most 48.6 and 36.3 mm off.

## Slow and fast balls from one place (offline rally, lines +-0.2 m, 20 balls each)

| Table edge ahead of the robot | 4 to 5 m/s | 5 to 6 m/s | 6 to 8 m/s |
|---|---|---|---|
| 1.05 m (before) | 20 of 20 at 4 to 5.5 m/s | | 8 |
| 1.15 m | 18 | 20 | 8 |
| 1.25 m | 13 | 19 | 10 |
| 1.35 m | 5 | 16 | 16 |
| 1.35 m, body shift toward the table for slow balls | 18 | 19 | 15 |

Fast balls need the time, slow ones drop too low on the way. The robot now stands 1.35 m from the table and shifts its body up to 0.20 m toward it for slow balls (`returnFore`), chosen once per ball from its measured speed.

From the new place the camera is further from the ball. The network was trained again for it, with balls up to 8.5 m/s: 27 / 35 / 48 rad/s at 0.25 s before the hit, 26 / 23 / 39 at 0.15 s (spin at launch).

## Ball filter with spin

With early, rough spin estimates the filter left its gate at the bounce, restarted (19 of 60 flights) and lost the points for the spin. Now it allows for the spin's error (`q_spin` 0.30, `sig_vspin` 0.4 m/s at the bounce), and a restart within one flight keeps the points. 60 offline balls, 4 to 8 m/s, strong spin, noise-free robot pose: no restart, mean NIS 3.0 (ideal 3), spin at the hit 20 / 25 / 41 rad/s rms (before 22 / 79 / 69), ball position at most 15 mm off.

## Balls from 4 to 8 m/s, full simulation (+-0.2 m, no spin, 10 balls per flight)

| Version | True state (seed 1) | Estimated state (seed 2) |
|---|---|---|
| Table 1.35 m ahead, forward shift up to 0.20 m | 7 | 4 of 5, then fell forward |
| Shift up to 0.12 m, swing aims from where the body will be at the hit | 7 (2 in the net) | 6 (2 in the net) |
| Table 1.25 m, late changes of the hit limited to 3.4 rad/s | 8 (1 in the net) | 7 |
| Full joint friction and Coriolis torque in the swing | 9 | 7 |
| Body leans back up to 0.20 m for balls above 5.6 m/s | 9 | 8 |

- The fall: with 0.20 m of shift and the arm stretched the centre of pressure was only 45 to 87 mm behind the front feet, on the true state too. With at most 0.12 m the offline rally returns as many balls (27 of 40).
- Late changes of the hit asked the joints for up to 19 rad/s offline (motor: 3.14). `swingRef` now goes only as far toward the new hit as 3.4 rad/s allows.
- The blade was up to 30 % too slow upward and 1 to 4 deg too low: the joints of the simulated Z1 have the motor model's damping (0.5 N m s/rad) and also the URDF's (1.0, shoulder 2.0). The swing's feedforward had only the first. The plant is unchanged. `armCarry` still uses 0.5 (not tried with 1.5).
- A gate that counts a ball as spinless until the network clearly sees spin made no difference (30 balls each: easy 25 against 24, fast 21 to 22 against 23, spinning 16 against 15). Not used.
- Fast balls are limited by the arm's reach, not by the estimate: offline 27 of 40 with the true ball as with the estimated one (easy balls 38 against 32). Those above 6.4 m/s that bounce near the net arrive about 1 m high. Leaning back 0 / 0.12 / 0.20 m returned 11 / 14 / 17 of the 22 balls above 6 m/s, easy balls unchanged.
- Tried without gain: training the spin network with spinless balls or with errors of the robot's pose; swinging on instead of giving up a ball; planning from a higher cost.
- Balance: with 0.12 m forward or 0.20 m back the least margin was still 73 to 82 mm on the estimated state (120 to 280 mm on the true state). The longer stance (`P.ret.long` 0.06 m) raised it to 104 mm in the same flight (7 of 10 returned).

Balls up to 0.75 m to the side at 4 to 5 m/s, true state, with the new swing: 6 of 10 with the body shift only, 1 of 10 with trotting side steps (`step_t0` 0.15; roll up to 14 deg, base up to 0.68 m away). The four misses bounce on the table and drop beside its corner, 0.25 to 0.5 m past the reach: they need a step of its own, two quick diagonal swings, which is not built.

Wide, fast and spinning together (+-0.45 m, nozzle +-0.5 m, 4 to 8 m/s, spin up to 50/150/150 rad/s), estimated state, seed 3: 2 of 10, no fall, slip 12.6 mm, FUN-05 max 104 mm.

Two errors behind that result, both fixed:
- `launchBall` aimed balls with spin as if they had none: balls 6 and 8 flew past the end of the table without a bounce (offline 7 of 60 such balls). It now allows for the curve and the bounce (60 of 60 legal, 3 mm rms beside the aim).
- `ballEkf` kept the spin points of a returned ball for the next one when that started within 0.4 m of it (ball 4: +200 instead of -115 rad/s). A ball that was flying away from the robot now always ends its flight.

After both, estimated state: seed 3 6 of 10, seed 4 7 of 10, no fall, slip 12.9 mm at most, FUN-05 max 47 mm. The balls of seed 3 are not the same as before, since the launcher aims differently. Six misses are balls that the planner gave up (five fast ones about 1 m high, 0.05 to 0.32 m beside the robot's middle; those 0.36 to 0.66 m to the side were returned; one slow one never had a plan), one landed wide.

Side shift for balls farther out (`lean_far` 0.05 to 0.20 m): offline 25 instead of 22 of 40 mixed balls, all of it from balls far to the left. In the full simulation, estimated state, no gain: seeds 3 and 4 again 6 and 7 of 10. Safe: seed 2 at +-0.75 m (the seed that tipped over with the narrow stance) 5 of 10 without a fall; least sideways margin in all three flights 100 mm. Kept. Tried without gain: allowing for the spin's curve in the shift, a quicker shift (13 instead of 9 rad/s).

## Measured rubber (2026-12-29)

`paddleBounce` replaces the assumed paddle bounce in the plant (`plantBall`) and in the swing calculation (`strikeSolve`). It is a network of 3 inputs, 2 x 32 tanh units and 3 outputs (1,283 parameters), trained on 622 measured hits of racket 2 (offensive blade, smooth allround rubber) of the tt_rackets data (Gossard 2026, arXiv 2604.11349, MIT licence). On 156 unseen hits: 0.20 m/s and 7 rad/s. No overfitting (error on unseen hits not above the training error for 8 to 64 units). Outside the measured speeds it goes over to `ballBounceSpin` with values fitted to the same hits. `params.ball.net_on = 0` switches back.

Limit: the plant and the planner use the same network, so these flights do not show the effect of a wrong rubber model.

- Swing calculation alone: 200 of 200 planned hits land on the aim; blade speed median 1.95 instead of 1.71 m/s.
- Full simulation, EKF, 10 balls each: easy balls 9 (one in the net), wide + fast + spin seed 3: 6, seed 4: 7 (same as before). No fall, slip up to 14.0 mm, FUN-05 max 46.5 mm.
- Missions on the version before the measured rubber, EKF: seed 2 9 of 10 (FUN-05 max 93 mm), seed 3 10 of 10 (59 mm); both successful, no spill.
- TT4D sample (10 rallies, 72 flights): the two spin estimates in the files do not agree in topspin (correlation 0.0), 36 % of the fitted spins are at the limit; not used.

## One quick side step (2026-12-29)

`P.quick`: each diagonal pair swings once (0.2 s) to its place beside the robot, then it stands and leans; back the same way once the body is over its feet. Balls up to 0.75 m to the side, 4 to 5 m/s, true state, seed 1; the body shift alone returns 6 of 10.

| Version | Returned | |
|---|---|---|
| 1 | 0 of 5 | fell on ball 5: a second round of swings was already scheduled when the step ended |
| 2 | 0 of 3 | fell on ball 3: a 0.35 m step crossed the legs, and the step home began while the body still leaned |
| 3 (at most 0.20 m, body back first) | 2 of 10 | no fall, roll up to 11 deg |

The feet are in place 0.6 s after the launch, but the body follows its reference about 0.2 s late (0.22 m of 0.34 m at 0.7 s) and is still moving when the swing has to start. Switched off.

## Place at the table from the lidar (2026-12-29)

The estimator adds up steps and turns. After the mission (seed 2) it was [12 40 46] mm and -2.2 deg off at the table, and the predicted ball position up to 93 mm (FUN-05, limit 50 mm). The lidars see the underside and rim of the table; `tableFit` compares that outline with the known table.

- Fit alone, 20 random errors up to 6 cm and 3.4 deg, 20 frames (2 s): found in 19 of 20, mean error x -0.5, y -3.6 mm, heading -0.32 deg, height 0.0 mm (std 0.6, 4.8 mm, 0.10 deg). 40 frames: 20 of 20, y -1.9 mm.
- Full simulation, EKF started [30 40 30] mm and -2.2 deg off (`returnRun`, `'EstErr'`, seed 2, 4 balls): after 3 s [-2 4 -1] mm and 0.39 deg; 4 of 4 returned, FUN-05 max 17.1 mm, slip 9.0 mm.
- Limits: the table's place, size and thickness are known, only its slab is modelled (no legs, no net), and nothing else stands at its height.

## Real flights with measured spin: SpinDOE (2026-12-29)

232 real flights with a measured spin each (cogsys-tuebingen/spindoe). 110 clean arcs before the bounce were compared with the flight model.

- The measured spins do not explain the paths. A free 3x3 matrix between spin and side force leaves 8.63 mm, shuffled spins 8.59 to 9.05 mm. Reversed or shifted rows do not help. Cause unknown.
- With a free spin per flight and the simulation's drag and Magnus constants, the paths are followed to 3.3 mm (median).
- So the set can check the flight model, not the spin network, which stays tested on simulated flights only.
- Mission seed 2 with the place from the lidar (EKF): success, 10 of 10 balls, FUN-05 max 25.1 mm (before 93), slip 8.5 mm.

## End of the game and hand angles (2026-12-29)

- Mission seed 3 with the place from the lidar: 9 of 10 balls, FUN-05 max 20.3 mm (before 59.2), no fall, no spill, but not DONE: the last ball lay at the net in view, so `t_no_ball` never ran out. `ballMoving`: a tracked ball counts only when it is 1 m from where it last counted. Its speed is no use, the estimate of a still ball reaches 11 m/s when the filter restarts. On both saved missions the rule ends the game within 9 s of the last launch.
- All 5 misses of balls above 6 m/s in the mixed flights passed 6 to 25 cm left of the base's middle. More or earlier body shift: 8 to 9 of 16 offline, as before. The planner tried two hand angles; -60 deg lowers the cost at 20 to 30 cm from 1.25, 1.29, 0.97 to 1.11, 0.90, 0.84 (limit 1.05).
- Five hand angles (-90 -75 -60 -45 -30 deg) offline, 5.5 to 8 m/s, wide, with spin: 33 of 48 instead of 26 of 48 on the same balls (11 against 9 of 16, 22 against 17 of 32). Two balls were hit before their bounce.
- Balls less than 20 cm from the middle stay beyond the arm.
- Mission seed 3 repeated with the end-of-game rule:  success 1 | margin 0.53 | shin 0.0 cm | returned 9 of 10 | last mode DONE MB seed 3: 9 of 10 returned, FUN-05 max 20.3 mm, slip 8.7 mm
- Five hand angles in the full simulation (EKF, before -> now): easy balls 9 -> 10 of 10, mixed seed 3 6 -> 7, seed 4 7 -> 7. No fall, slip up to 14.0 mm, FUN-05 max 45.2 mm.
- Tests of this version: interfaces 61 of 61, smoke 3 of 3, plant 30 of 30, unit 270 passed and 1 filtered (4 of them after a fix of `scanOffline`), ball end rule 3 of 3. After the hand angles only tTableTennis and tKeepUp were repeated (27 of 27).
- Final version (five hand angles): all suites pass, 367 passed, 1 filtered. Missions on the EKF:
  - MB seed 0: 10 of 10 returned, FUN-05 max 25.4 mm, slip 9.7 mm (success 1)
  - MB seed 3: 10 of 10 returned, FUN-05 max 17.7 mm, slip 8.7 mm (success 1)

## Aim (2026-12-29)

Where the returned balls land, against the aim point (2.06 m behind the near edge, centre line). Full simulation, EKF, version of the morning: easy balls 18 cm (median), wide, fast, spinning balls 29 cm, at most 74 cm.

Cause, from 24 returned balls: the landing point was computed again with one input after the other set to its true value (rms, cm).

| Input | easy | with spin |
|---|---|---|
| estimated spin | 17 | 42 |
| estimated place and speed of the ball | 2 | 5 |
| blade angle | 6 | 5 |
| blade speed | 17 | 17 |

- Spin: `spinNet` sees the last 45 frames only. The side spin bends the path by a few cm over the whole flight, so the start of the flight matters. `spinFit` (`ballFit`) fits the flight model with one bounce to all points since the launch, damped Gauss-Newton, prior 30 / 90 / 90 rad/s around zero. The network gives the start value and the spin for the first 16 points, and takes over while no fit explains the points (chi-square per value above 2).
- On the camera data of the saved flights, 0.15 s before the hit, balls with spin: 6 / 15 / 19 rad/s (corkscrew / top-back / side) instead of 12 / 28 / 75. The network's estimate as prior was worse for top spin (32 to 34), so it is not used as one.
- Offline, the same 72 balls (4 to 8 m/s, wide, 50 / 150 / 150 rad/s): landing 8 cm (median) instead of 28, 41 returned with both.
- Without the network (`fit.net` false, now the default): the fit starts from no spin, and from 120 rad/s top / back and 100 rad/s side spin when that does not explain the points; no spin is assumed for the first 16 points. Offline, the same balls with / without the network: 80 balls 48 / 48 returned, landing 10 / 9 cm (median), spin part 13 / 13 cm rms; ball unlike the robot's model, 40 balls: 27 / 27 returned, 7 / 9 cm. The network is no longer needed.
- The fit uses the flight model the simulated ball follows. With drag, Magnus factor, friction, grip and restitution of the ball up to 5 / 10 / 12 / 12 / 1.5 % off: 13 instead of 27 cm (48 balls). With twice that: 21 cm (24 balls) against 25 (40 balls). On a real robot these constants have to be measured.
- Blade speed: in single hits 0.3 to 0.9 m/s too slow. The filter's settings (`q_spin`, `sig_vspin`) were made for a spin 40 to 60 rad/s off, so the planned hit followed the camera's noise, up to 3 cm between two plans shortly before the hit, and the arm motors reached their torque limits (30 / 60 / 30 Nm). Now `q_spin_fit`, `sig_vspin_fit` apply while the fit explains the points, and `swingRef` takes a late change only as far as the motors allow (`u_lim`), the speed of the hit first, then its place. Offline with an arm model the limit is reached in 4 of 27 hits instead of 15 of 37.
- Aim point: `target_zone` 3 and `aim_point` in `MissionCmdBus` (IFACE 1.5), any point on the far half, at least 0.10 m inside its edges and 0.25 m behind the net. `missionParams`: `P.zone`, `P.aim`. Offline, 5 points including the corners, 4 to 6 m/s with spin: 8 to 20 cm (median), 38 of 50 returned.
- Full simulation, EKF, 10 balls each (landing of the returned balls):

| Flight | returned before / now | landing median (cm) before / now | largest now (cm) | FUN-05 max now (mm) |
|---|---|---|---|---|
| wide, fast, spinning, seeds 3 and 4 | 14 / 15 of 20 | 29 / 11 | 34 | 27.4 |
| easy, seed 1 | 10 / 10 of 10 | 18 / 13 | 28 | 25.6 |
| 4 to 6 m/s with spin, aim point (2.35, -0.40), seed 5 | - / 9 of 10 | - / 14 | 63 | 29.2 |

  No fall, foot slip at most 14.1 mm. The largest miss (63 cm) is a ball whose side spin was still 86 rad/s off.
- Final version, without the network, EKF: seeds 3 and 4 15 of 20 returned, landing 13 cm (median), at most 32 cm, FUN-05 max 23.7 mm, slip 14.1 mm. Full mission seed 3: success, 10 of 10 returned, landing 13 cm (median), at most 39 cm, FUN-05 max 22.4 mm, slip 8.7 mm, no fall, no spill.
- Tests: full suite 369 passed, 0 failed, 1 filtered (before the network was switched off); after it tTableTennis (without the Coriolis test) and tBallFilter 22 of 22.
