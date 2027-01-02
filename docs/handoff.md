# Handoff for new threads

Updated 1 January 2027. The final runs were flown with commit `66313d2` on `main`; the models have not changed since. Read this first, then `CLAUDE.md` (rules), then only the documents your topic needs. Every design change, with its numbers and what was rejected, is a row in `docs/reference/decisions.md`.

**In one paragraph:** the full mission works on estimated state: scan, pick up the cup, up the stairs, backward down again, cup back on its pedestal, paddle, ten table tennis balls. Learned legs for the stairs (reinforcement learning in MuJoCo) are selectable as controller L, climb at 0.4 m/s: `docs/design/rl-stairs.md`. Final runs on seeds 0 to 20: controller W passes 19 of 21 missions and carries the cup in 21 of 21, the learned legs 17 and 20 of 21: `docs/results.md`.

| For | Read |
|---|---|
| Task, scoring, rules of the challenge | `docs/reference/challenge-brief.md` |
| Requirements (STR-04, CUP-05, ...) and their levels | `docs/design/requirements-and-metrics.md` |
| Buses, rates, frames | `docs/design/interface-contracts.md`; the truth is `interfaces/defineInterfaces.m` (IFACE 1.5) |
| Table tennis | `docs/design/table-tennis-mission.md`, `docs/design/table-tennis-spin.md` |
| Learned stair climbing | `docs/design/rl-stairs.md` |
| Controller W against the learned legs: gait, foot forces, joint torques, limits | `docs/analysis/controller-comparison.md` |
| Measurements up to 26 December | `docs/gates/G0.md` to `G4.md` (history, not updated) |

The shared files of the Claude project hold copies of these documents without the `docs/` in front (`handoff.md`, `design/`, `reference/`, `gates/`), copied on 30 December. The repository is the original; `G4.md` at the top level there is an old copy of 18 December.

## Goal and dates

MathWorks Global Student Challenge 2026: a Unitree B2 with a Z1 arm in Simscape Multibody, controlled from Simulink and Stateflow. Tasks: 360-degree scan, stairs, a cup of water up the stairs, and a fun task (table tennis).

Mauro moved the dates forward on 26 December and wants nothing dropped. The gate dates in `docs/design/milestones.md` are the old plan.

| Date | Target | State on 1 January |
|---|---|---|
| 3 January | Walking controller frozen | Done. Frozen for the final runs |
| 10 January | Nominal mission works from start to end | Done 27 December |
| 15 January | Fun task done, feature freeze | Done: table tennis 29 December, learned legs 31 December |
| 19 January | Final randomised runs on the EKF | Done 1 January. Instead of the baseline D the learned legs are compared |
| 22 January | README and video finished, submitted (hard deadline: 5 March) | README and results page done. No video yet |

Next: the video, registration and submission. Useful if there is time: full missions with the corrected paddle pick-up, the fault cases (MIS-04, MIS-05), chart coverage (MIS-06).

## What exists

| Part | State |
|---|---|
| Plant, scan, stair detection, state estimator (EKF) | Working |
| Walking (controller W) | Trot and crawl on flat ground, uneven ground and up and down the stairs, on the EKF. Going down is always backward: facing down, the shins pass through the steps |
| Side pushes on the stairs (0.2 s) | 200 N climbing and 300 N descending: 21 of 21 stay up, 19 meet every stair Must |
| Cup | Crawl on the stairs and trot on flat and uneven ground without spilling |
| Mission (Stateflow) | `STAND -> SCAN -> APPROACH_PEDESTAL -> PICK_CUP -> CLIMB -> AT_TOP -> DESCEND -> RETURN_CUP -> PLACE -> PICK_PADDLE -> TO_TABLE -> PLAY -> DONE`, `missionRun(seed, 'StateSource', 'EKF')`, 175 s. **Up to the end of the descent** (27 December, about 90 s): seeds 0 to 20 all pass, spill margin 0.38 to 0.53, every stair Must met; seeds 21 to 24, never tuned on, pass too. **With table tennis, final runs** (1 January): seeds 0 to 20, 19 of 21 pass, the cup never spills (margin 0.75 to 0.83), every stair Must met |
| Empty hand | Noticed from the arm torques (`heldCup`); the robot picks up again, up to three times. Without a cup it folds the arm and stays standing. The same for the paddle (1 January): found with the wrist camera (`paddleFind`), weighed at rest (`heldCup`), three tries, then DONE. Pick-up alone, about 4 minutes a run: `paddleSet('missed')`, `paddleSet(17, 'Slip', 1, 'StopTime', 32)` |
| Table tennis | Level 1 (keeping the ball up, standing): 57 hits in 30 s, `keepUpRun(32)`. Level 2 (launcher, standing), 28 December: `returnRun(10, 'Seed', s, 'StateSource', 'EKF')`, seeds 1 to 20 200 of 200, 20 in a row on seed 21 (final runs, 1 January: 192 of 200), foot slip at most 11 mm. Aimed returns `'Zone', 1` or `2`: 20 of 20 in the asked half; balls up to 0.5 m to the side `'Side', 0.5`: 59 of 80 over seeds 1 to 8 without steps (59 of 64 within reach, 0 of 16 beyond 0.80 m to the left of the base). `offlineRally` tests planner settings in seconds |
| Learned legs on the stairs | Controller L, `missionRun(seed, 'StateSource', 'EKF', 'Controller', 'L')`. MuJoCo: 48 of 48 up and down at 0.4 m/s with the cup. Full mission in Simscape, seed 0 (31 December): passes, 10 of 10 balls, done after 120 s (W: 165 s); with the last correction of the cup estimate flown again up to the put-down, water at most 4.1 mm. Seeds 1 and 2 flown on the stairs only, up and down: no fall, no spill. `docs/design/rl-stairs.md` |
| RL residual (cup correction) | Dropped; only the interface exists (`models/rl/rl_policy.slx` is a placeholder). The learning work went to the stairs instead |

**Missing for the full mission:** the fault cases (MIS-04 new scan after a poor map, MIS-05 slow down when the cup is at risk) and the chart's coverage (MIS-06). It climbs at the crawl. The trot climb with the cup works on its own (seeds 0 to 2, 4.6 s on the stairs, `docs/analysis/controller-comparison.md`), but has not been tried in the mission, nor the way down.

**Table tennis in the mission, 29 December:** after the descent the cup goes back on its pedestal, the robot takes the paddle from its stand, turns to the table, corrects its place from the table's outline in the lidar and returns 10 balls. Seeds 0 and 3: predicted ball position at most 25 and 18 mm off (Must 50). Wide, fast and spinning balls (`returnRun`, seeds 3 and 4): 15 of 20. Design and results: `docs/design/table-tennis-mission.md`, `docs/design/table-tennis-spin.md`.

**Aim, 29 December:** the spin comes from a fit of the flight physics to all camera points (`spinFit`), the spin network is off (`fit.net`). Returned balls land 13 cm (median) from the aim point, wide, fast, spinning balls, estimated state. Any point on the far half: `returnRun(..., 'Aim', [2.35 -0.40])`, in the mission `P.zone` 3 and `P.aim` (IFACE 1.5). Details: `docs/design/table-tennis-spin.md`, section Aim.

**Missing for table tennis:** keep-up while walking, balls out of reach, fast balls less than 20 cm from the robot's middle. Steps will not fix the fast ones: see "Tried and dropped". Mauro decided on 30 December to leave table tennis as it is.

## Running and testing

**Save simulation time (Mauro, 30 December).** Do not fly the whole mission to test one part of it.

1. Leg networks: judge them in MuJoCo, with the cup (`tools/rl/cupsim.py`, 48 robots in about a minute, moving arm and water), and fly only a finished change once in Simscape. MuJoCo has no controller W and replays recorded errors of the state filter, so it cannot show faults of the hand-over or the filter.
2. Simscape: fly only the part that changed (`stairCupRun`, `downSet`, `returnRun`, `walkRun`). One climb takes about 9 minutes.
3. The full mission: once, at the end, before asking for the commit.

- `setupProject` first, then `runTests` (parts: `'unit'`, `'interfaces'`, `'smoke'`). The full set takes about 50 minutes.
- Every flight is saved in `results/runs` and can be plotted later: `openRun('list')`, `plotRun`, `replayRun` (3-D video). `compareLegs` and `compareVideo` put controller W and the learned legs side by side on the stairs (figures, table, video in `results/compare`). These files are not in git.
- One flight: `walkRun('TROT', 3.0, 9.5, 'Env', 'S17', 'Perception', 'REAL', 'Controller', 'W', 'StateSource', 'EKF', 'Seed', 1)`. One flight of 10 s takes about 3 minutes. The mission took 20 to 28 minutes when it ended after the descent (90 s); with table tennis it is 175 s long and takes longer.
- Sets of flights, in `tools/flights`: `pushRep` (pushes on the stairs from shifted starts), `trotEkf`, `pushCupE`, `roughCup`, `missionSet` (full missions), `downSet` (only the way down with the cup, 13 minutes). Also `stairCupRun`, `missionRun`, `keepUpRun` and `returnRun` in `tests/walk`. `tools/tennis/offlineRally` tests table tennis settings in seconds.
- **Flights while you edit:** never edit the sources of a copy that is flying. Make a second copy with `tools/flights/syncCopy.sh <repo> <copy>` and fly there with `runCopy.sh`.
- At most three MATLABs at once on this PC, and start them about 90 s apart, or `interfaces.sldd` clashes and one dies.
- Last full test run: 1 January, 390 passed, 0 failed (in parts; the perception tests again after the last change to `paddleFind`).
- **Changed a `*Params.m` file?** Simulink does not notice. Use `'Rebuild', 'force'` once; `runCopy.sh` does.
- The compiled plant can only be built on its own (else "non-tunable (RT)"): `walkRun`, `missionRun`, `keepUpRun` and `returnRun` do that themselves (`ensurePlant`, about 6 min in a fresh clone). After `buildPlant`, start a fresh MATLAB first.
- Some sources have Windows line endings, where multi-line search and replace silently does nothing. Check the diff after a scripted edit.

## How the controller works

Planner (50 Hz: footholds, body path) -> MPC (100 Hz: foot forces over 0.3 s) -> force QP (500 Hz: adds a pose PD, friction and torque limits) -> joint torques. Legs in the air follow swing paths with their own joint limits.

Settings that look odd but have a reason:

- **MPC on time:** forces 10 ms late made 4 of 6 pushed flights fall. It now takes about 0.5 ms.
- **`M.k_arm = 1`:** the torque of a body beside its feet. Without it a sideways offset of 10 cm rolls the body.
- **The pose PD can override the MPC.** Look there first when the forces differ from the plan.
- **Late feet:** they count as landed from 36 N, not from the contact flag at 60 N, and come back to their foothold while lowering.
- **Water moves at about 3 Hz.** Keep step rhythms away from it.
- **Feet stay 5 cm from the side edge** of the stairs, because the measured edge jumps by up to 4 cm.

## Tried and dropped

- LQR footholds on the descent (still in the code, off: `P.s2s_dn = 0`)
- 7 or 8 cm side margin on the stairs
- Fewer MPC variables, and predicting the state over the 10 ms delay
- Integral action or slowing the reference against the body lag on the descent
- Learned friction limits for slippery stairs: use the crawl at friction 0.3
- Backflip: Mauro decided against it
- Side steps for wide balls: trotting and one quick step both returned fewer balls than shifting the body. Floor grip (friction 0.6) allows a 40 cm move in 0.52 s at best, too slow for the fast balls, so a learned step would not help either
- Standing sideways to the table: 54 instead of 50 of 76 hard balls at best, offline, for a new stance, camera place and arm limits
- Standing further right at the table (no net gain); a ready pose with a more bent elbow (57 instead of 53 of 76 and 52 instead of 50 of 77, offline; not adopted)
- Spin network: replaced by a fit of the flight physics (`spinFit`), off with `fit.net`

## Open problems

- **Full mission not flown since the paddle fix.** In the final missions the paddle was missed in 5 of 42 (W seeds 16 and 19, L seeds 12, 13 and 18), because the estimated pose is 2 to 3 cm and 0.8 to 2.5 deg off after the stairs and the stand's place was taken as known. Now the wrist camera finds the handle; from those five places the pick-up alone works 5 of 5, hand at most 2.4 mm from the handle (`docs/results.md`). Mauro decided against repeating the full missions for it.
- **MIS-03 is not met:** the torque jumps at a change of task by up to 27 % of the motor limit (W) and 41 % (L), 20 % is allowed.
- **Cup numbers from before 31 December 2026** were flown practically without water damping: first the cup accelerometer in the plant was wrong, then the estimate ignored a cup that had been picked up (`docs/reference/decisions.md`). The final runs are the first ones with both corrected.
- Climb seed 1 with a 200 N push misses a stair Must in 2 of 4 flights. In one of them (start shift k4, run `pushup_EKF_f1_R_t420_200N_s1_k4`) the front right knee still reaches its limit for 74 ms while the leg carries weight.
- 300 N on the climb (2 of 4 fell) and 400 N on the descent (most fell), last flown on 24 December.
- The trot at friction 0.3 is unreliable.
- `swing_collision_count` and `arm_contact` in the plant are constants, so STR-05 and STR-10 are not tested. Use `metrics.shinContact` for shins; some pushed descents touch a step by up to 13 mm.
- Controller D falls at once at the crawl. No longer needed: the comparison is W against the learned legs.

## Lessons

- **One flight proves little.** Repeat a close case at least 8 times with the start shifted by 0.1 mm, and always include seeds you did not tune on.
- **Identical numbers mean your change did not run.** Check that before drawing conclusions. Planner settings are read when the model loads: fly each variant in a fresh MATLAB.
- **To find a cause,** compare two nearly identical flights at the moment they split.
- After a fix on the climb, fly the descent too, and the other way round.

## Working with Mauro

- Ask before every commit and push. Editing and simulating need no question.
- State the goal and expected result of a batch before it runs, and compare afterwards.
- Never sit idle while a job runs or after it ends: set a check for every long job.
- Explain in plain words, with the result first.
