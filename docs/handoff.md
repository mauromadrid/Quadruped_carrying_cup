# Handoff for new threads

Written 26 December 2026, branch `g2-walk-scan`. Read this first, then `CLAUDE.md` (rules), then only the documents your topic needs. Every design change, with its numbers and what was rejected, is a row in `docs/reference/decisions.md`.

## Goal and dates

MathWorks Global Student Challenge 2026: a Unitree B2 with a Z1 arm in Simscape Multibody, controlled from Simulink and Stateflow. Tasks: 360-degree scan, stairs, a cup of water up the stairs, and a fun task (table tennis).

Mauro moved the dates forward on 26 December and wants nothing dropped. The dates in `docs/design/milestones.md` are the old plan.

| Date | Target |
|---|---|
| 3 January | Walking controller frozen |
| 10 January | Nominal mission works from start to end |
| 15 January | Fun task done, feature freeze |
| 19 January | Final randomised runs on the EKF |
| 22 January | README and video finished, submitted (hard deadline: 5 March) |

Order: nominal mission first, then table tennis. RL training runs at night. The README is written alongside.

## What exists

| Part | State |
|---|---|
| Plant, scan, stair detection, state estimator (EKF) | Working |
| Walking (controller W) | Trot and crawl on flat ground, uneven ground and up and down the stairs, on the EKF. Going down is always backward: facing down, the shins pass through the steps |
| Side pushes on the stairs (0.2 s) | 200 N climbing and 300 N descending: 21 of 21 stay up, 19 meet every stair Must |
| Cup | Crawl on the stairs and trot on flat and uneven ground without spilling |
| Mission (Stateflow) | `STAND -> SCAN -> APPROACH_PEDESTAL -> PICK_CUP -> CLIMB -> AT_TOP -> DESCEND -> DONE`, `missionRun(seed)`, on the EKF: up the stairs and backward down again with the cup, about 90 s. 27 December: seeds 0 to 20 all pass (spill margin 0.38 to 0.53, every stair Must met; decisions.md, 2026-12-27). The fun task goes into AT_TOP |
| Table tennis | Level 1 (keeping the ball up, standing): 57 hits in 30 s, `keepUpRun(32)`. Level 2 (launcher, standing), 28 December: `returnRun(10, 'Seed', s, 'StateSource', 'EKF')`, seeds 1 to 20 200 of 200, 20 in a row on seed 21, foot slip at most 11 mm. Aimed returns `'Zone', 1` or `2`: 20 of 20 in the asked half; balls up to 0.5 m to the side `'Side', 0.5`: 59 of 80 over seeds 1 to 8 without steps (59 of 64 within reach, 0 of 16 beyond 0.80 m to the left of the base). `offlineRally` tests planner settings in seconds |
| RL residual | Only the interface: `models/rl/rl_policy.slx` is a placeholder. No training model, reward or trained policy |

**Missing for the full mission:** the fault cases (MIS-04 new scan after a poor map, MIS-05 slow down when the cup is at risk). An empty hand is noticed from the arm torques (`heldCup`) and picks up again, up to three times; without a cup the robot folds the arm and stays standing. It climbs at the crawl; the trot climb with the cup has not been tried in the mission.

**Table tennis in the mission, 29 December:** `missionRun(seed, 'StateSource', 'EKF')` goes on after the descent: cup back on its pedestal, paddle from its stand, turn to the table, 10 balls (175 s). Seeds 0 and 3 pass, 10 of 10 balls, predicted ball position at most 25 and 18 mm off. Wide, fast and spinning balls, two seeds: 7 and 7 of 10. Design and results: `docs/design/table-tennis-mission.md`, `docs/design/table-tennis-spin.md`.

**Aim, 29 December:** the spin comes from a fit of the flight physics to all camera points (`spinFit`), the spin network is off (`fit.net`). Returned balls land 13 cm (median) from the aim point, wide, fast, spinning balls, estimated state. Any point on the far half: `returnRun(..., 'Aim', [2.35 -0.40])`, in the mission `P.zone` 3 and `P.aim` (IFACE 1.5). Details: `docs/design/table-tennis-spin.md`, section Aim.

**Missing for table tennis:** keep-up while walking, steps toward balls out of reach (a quick side step was tried and is off), fast balls less than 20 cm from the robot's middle.

## Running and testing

- `setupProject` first, then `runTests` (parts: `'unit'`, `'interfaces'`, `'smoke'`). The full set takes about 50 minutes.
- Every flight is saved in `results/runs` and can be plotted later: `openRun('list')`, `plotRun`, `replayRun` (3-D video). These files are not in git.
- One flight: `walkRun('TROT', 3.0, 9.5, 'Env', 'S17', 'Perception', 'REAL', 'Controller', 'W', 'StateSource', 'EKF', 'Seed', 1)`. One flight of 10 s takes about 3 minutes, the mission about 20.
- Sets of flights, in `tools/flights`: `pushRep` (pushes on the stairs from shifted starts), `trotEkf`, `pushCupE`, `roughCup`, `missionSet` (full missions, about 28 minutes each), `downSet` (only the way down with the cup, 13 minutes). Also `stairCupRun`, `missionRun` and `keepUpRun` in `tests/walk`.
- **Flights while you edit:** never edit the sources of a copy that is flying. Make a second copy with `tools/flights/syncCopy.sh <repo> <copy>` and fly there with `runCopy.sh`.
- At most three MATLABs at once on this PC, and start them about 90 s apart, or `interfaces.sldd` clashes and one dies.
- **Changed a `*Params.m` file?** Simulink does not notice. Use `'Rebuild', 'force'` once; `runCopy.sh` does.
- The compiled plant can only be built on its own (else "non-tunable (RT)"): `walkRun`, `missionRun` and `keepUpRun` do that themselves (`ensurePlant`, about 6 min in a fresh clone). After `buildPlant`, start a fresh MATLAB first.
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

## Open problems

- Climb seed 1 with a 200 N push misses a stair Must in 2 of 4 flights. In one of them (start shift k4, run `pushup_EKF_f1_R_t420_200N_s1_k4`) the front right knee still reaches its limit for 74 ms while the leg carries weight.
- 300 N on the climb (2 of 4 fell) and 400 N on the descent (most fell), last flown on 24 December.
- The trot at friction 0.3 is unreliable.
- `swing_collision_count` and `arm_contact` in the plant are constants, so STR-05 and STR-10 are not tested. Use `metrics.shinContact` for shins; some pushed descents touch a step by up to 13 mm.
- Controller D falls at once at the crawl. It is meant as the baseline in the final comparison, so it needs a fix or another baseline.
- The final comparison needs about 600 runs. At the present speed that does not fit in a few nights; plan it early.

## Lessons

- **One flight proves little.** Repeat a close case at least 8 times with the start shifted by 0.1 mm, and always include seeds you did not tune on.
- **Identical numbers mean your change did not run.** Check that before drawing conclusions.
- **To find a cause,** compare two nearly identical flights at the moment they split.
- After a fix on the climb, fly the descent too, and the other way round.

## Working with Mauro

- Ask before every commit and push. Editing and simulating need no question.
- State the goal and expected result of a batch before it runs, and compare afterwards.
- Never sit idle while a job runs or after it ends: set a check for every long job.
- Explain in plain words, with the result first.
