# Milestone plan (v1.0, agreed 2026-12-10)

> **State on 30 December 2026.** The gate dates below are the plan of 10 December. Mauro moved them forward on 26 December: walking frozen 3 January, nominal mission 10 January, fun task and feature freeze 15 January, final runs 19 January, **submission 22 January 2027**. Current state and next steps: `docs/handoff.md`.
>
> | Gate | State |
> |---|---|
> | G0 to G3 | Built; reports in `docs/gates`. Controller D never got down the stairs without a fall |
> | G4 | Table tennis stays, no fallback needed (FUN-07): 200 of 200 standing returns. Cup carried on the flat and on the stairs. The reduced RL model for the cup was not started |
> | G5 | Cup and main stairs (S17) with W pass on 20 seeds, pick-up and full chain work. Not shown: the hard stairs S20 on set R (STR-03) |
> | G6 | EKF in the loop, mission chain done. Open: MIS-04, MIS-05, MIS-06, RL (now on the stairs, `docs/design/rl-stairs.md`) |
> | G7, G8 | Open. README draft exists |

Status: **agreed v1.0** (2026-12-10). Changes go through `reference/decisions.md`.
Owner: Orchestrator (agent 0). Gate evidence produced by Test & verification (agent 7), reviewed by the Reviewer (agent 8) and Mauro.
Builds on: requirements v1.0 (`design/requirements-and-metrics.md`), interface contracts v1.0 (`design/interface-contracts.md`), agent roster v2 (`design/agent-roster.md`), control architecture (`design/control-architecture-options.md`).

## 0. Dates that frame everything

| Date | What |
|---|---|
| Thu 10 Dec 2026 | Today: planning done (requirements v1.0, contracts v1.0), milestones next, then tooling |
| Thu 24 Dec 2026 to Fri 1 Jan 2027 | Holidays, assumed **reduced** availability (agents can run only when Mauro's machine runs Claude Code) |
| **Fri 12 Feb 2027** | **Feature freeze**: after this only bug fixes, tuning and result runs |
| **Fri 26 Feb 2027** | **Submission target** (DEL-05) |
| Fri 5 Mar 2027 | Hard deadline (registration and submission). The week 1 to 5 Mar is buffer only |

That is 11 working weeks to the submission target, about 2 of them weakened by the holidays.

## 1. How a milestone works

- **Each milestone ends in a gate.** A gate passes when (1) the listed Must requirements pass in the stated condition set (N = nominal, R = 20 randomised seeds), (2) the smoke suite and the interface compliance test pass, and (3) Mauro has reviewed a short **gate report** (one page: metrics table from `+metrics`, plots, what changed, open issues) and approved the commit/PR.
- **Gate early, gate small.** A milestone's Must gate uses the easiest condition set that still proves the capability (often set N with ground truth). The full set R + EKF + noise numbers are only required at G7 (results freeze). This keeps the expensive Monte Carlo runs out of the daily loop.
- **Parallel tracks.** Agents work in parallel against the stubs from M0. A track only waits on another track at the dependencies in section 3.
- **Review load on Mauro.** One gate per week at most, plus the fun-task review. Between gates, agents only ask for commits.
- **Slip rule.** If a gate slips more than 3 working days, the Orchestrator proposes a cut from the descope ladder (section 5) instead of moving later gates.

## 2. Milestones and gates

| Gate | Date | Milestone | Exit criteria (Must unless noted) | Main agents |
|---|---|---|---|---|
| **G0** | Fri 18 Dec | **Tooling and walking skeleton** | Simulink Agentic Toolkit model tools exposed to Claude Code; action-log hook writes the AI usage record (DEL-03 from day one); repo layout; `interfaces/defineInterfaces.m` generates `interfaces.sldd` (`IFACE_VERSION` 1.0); a stub per subsystem with its real ports; `b2z1_top.slx` runs end to end on stubs; `tInterfaceCompliance` and the smoke suite run from one command; `+metrics` skeleton with the first unit-tested functions (`runOutcome`, `spillMargin`, `waiterError`) | 0, 7, 8, 9, all for stubs |
| **G1** | Wed 23 Dec | **Plant: the robot stands** | B2 + Z1 composed URDF imported to Simscape (credited, DEL-06); arm mount position from the static-stability check (descending, three-leg support, arm extended, 0.5 kg); motor model and hybrid PD command; sphere-box contacts; ENV-FLAT, ENV-S17, ENV-S20 built from `ScenarioBus`; cup + slosh pendulum; IMU, encoders, foot force, cup IMU; `GroundTruthBus` complete. Robot stands for 10 s under joint PD. **NFR-01, NFR-02 pass.** Lidar and stereo sensor models may land in the holiday week | 1, 7 |
| **G2** | Fri 8 Jan | **Flat walking and the 360 scan** | Decoupled baseline **D** stands up, trots and crawls on ENV-FLAT (no fall, set N); lidar coverage study confirms the two-lidar layout (decision log); scan + elevation map: **SCN-01, 02, 03, 04, 06 on set N**; Mission chart runs `STAND -> SCAN -> WALK` | 1, 2, 3, 4, 6 |
| **G3** | Fri 22 Jan | **Stairs, baseline and perceived** | Stair model from the scan, **SCN-05 on set N**; footholds from the map, never GT stairs (**SCN-07**); **D climbs and descends ENV-S17 on set N** (STR-04, 05, 07, 08, 10 checked in that run); **W (SRBD MPC + whole-body QP) trots on flat** with **NFR-04** solve times measured; fun task: ball sim, ball EKF and **L1 keep-up (FUN-01)** standing | 2, 3, 4, 5 (training model), 7 |
| **G4** | Fri 29 Jan | **Fun-task review (FUN-07) and cup on flat** | **Go / fallback decision** on table tennis: if L2 return rate is below 50 % on set N, switch to door opening; waiter-motion cup reference + W carries the welded cup on flat with no spill (CUP-04, 05, 06 on set N); RL reduced training model runs and the first reward version trains | 3, 4, 5, 6 |
| **G5** | Fri 5 Feb | **Core tasks pass on set R (ground truth)** | With **W**, ground truth state, set R: **STR-01, STR-02, STR-03 (Must levels)**; **CUP-01, CUP-02 (Must levels)**; **FUN-02 >= 70 %** (or door-opening equivalent); **CUP-08** pick-up from the pedestal on set N; Stateflow sequence chains all task modes on ENV-MISSION (set N) | 3, 4, 6, 7 |
| **G6** | Fri 12 Feb | **Full system, feature freeze** | **EKF** with noise in the loop (NFR-03 trend check on a few seeds); **RL residual** integrated (W+RL runs on the full model, first H2 numbers); **MIS-01..05** on set N incl. fault injection (MIS-04 re-scan, MIS-05 slow-down); **MIS-06** coverage measured; NFR-05/06 checked so the results runs fit the week | 1, 4, 5, 6, 7 |
| **G7** | Fri 19 Feb | **Results frozen** | Full MC suite on set R with **EKF + noise**, for **D, W, W+RL** (section 8 benchmark table); all Must requirements green or documented as failing with cause; **NFR-07** one command from a clean clone regenerates every table and figure; **NFR-08** traceability matrix exported; **NFR-09** model checks clean; **DEL-04** at least 3 documented AI loops with before/after metrics | 7, 8, 9 |
| **G8** | Fri 26 Feb | **Submitted** | README complete (DEL-01); video 3 to 5 min, `#GlobalStudentChallenge2026` in the title (DEL-02); AI usage record 100 % (DEL-03); licences credited (DEL-06); repo public; form submitted | 9, Mauro |

## 3. Tracks and dependencies

```
            Dec                       Jan                                Feb
         14   21   28 |  4    11   18   25 |  1    8    15   22 | 1-5 Mar
Tooling  [G0]                             |                     |
Plant    [=====G1]~~~~[sensors]           |                     |
Percept.      [scan/map===G2][stairs=G3]  |                     |
Loco D        [stand/trot==G2][stairs=G3] |                     |
Loco W                  [MPC+QP flat==G3][stairs + cup =====G5] |
Cup ref                         [waiter ref + carry=G4]         |
RL                              [train model][reward loop====][integrate G6]
Fun task           [ball sim, EKF][L1=G3][L2 =G4 review][L2 set R G5]
Estim.                               [EKF ===========][in loop G6]
Mission  [stub][STAND/SCAN/WALK G2]   [all modes G5][faults G6]
Results                                                 [MC runs G7]
Deliver. [hook G0] ........ [README draft] [storyboard] [video, README G8]
```
`~~~` = holiday week, reduced work.

Hard dependencies (a track cannot finish before these):
1. Everything after G0 needs the interface dictionary and stubs. The Plant track starts immediately and does not wait for G0.
2. D and W locomotion need the G1 plant. Stairs need the G2 map (G3 runs with map footholds).
3. Cup carrying on stairs needs W on stairs and the waiter cup reference (G4), so CUP-01/02 land at G5.
4. The RL reduced model needs recorded body motion. It starts from **D** logs at G3 so training is not blocked by W, and is retrained on **W** logs after G5 if time allows (H3 depends on it).
5. Final numbers need the EKF (NFR-03), so the EKF must be in the loop by G6, one week before results.
6. The fun task needs W's strike task in the QP; until W is ready (G3), L1 runs on the D controller with an arm-only strike.

## 4. Compute budget (main schedule risk)

All simulation, RL training and the MC suite run on Mauro's machine, so compute is the shared bottleneck. Checked 2026-12-10: AMD Ryzen 7 5800HS, **8 physical cores / 16 threads, 16 GB RAM**, GTX 1650. Parallel Computing Toolbox is **not installed yet** and is needed for `parsim` and RL training: install before G0. With 16 GB RAM, **4 workers** is the planned count (a Simscape Multibody worker takes roughly 2 to 3 GB); 6 is possible if measured memory allows.

Rough sizing of the G7 results run: about 10 MC test cases x 20 seeds x 3 controllers = **~600 runs**. At a 30 s mission segment per run:
- real-time factor 0.05 (NFR-05 Must) -> ~600 s per run -> **~100 h** serial: does not fit;
- real-time factor 0.2 (NFR-05 Should) -> ~25 h serial, **~6 to 8 h on 4 parallel workers**: fits in one or two nights.

So the plan assumes **RTF >= 0.2 with `parsim` on 4 workers** for the results run. Actions: measure RTF at G1 and G2 (plant only, then plant + D); if it is below 0.2 by G3, drop `TS_CTRL` to 500 Hz (allowed by contract decision 3), simplify contact geometry, or trim the benchmark to fewer test cases for D. RL training and MC runs must not overlap: training gets the nights from G3 to G5, the MC suite gets the nights from G6 to G7.

## 5. Descope ladder (what goes first if late)

Cut from the top. Items further down are only cut with Mauro's explicit OK.

1. All Stretch items: FUN-04 aiming, Go2 + Z1, MuJoCo Playground.
2. FUN-03 footwork (L3), FUN-01 "while walking", CUP-09 push recovery.
3. CUP-03 (hard stairs with cup) and the Should levels on ENV-S20.
4. RL retraining on W logs (keep the D-trained policy, report H3 as is).
5. Fun task switches to the door-opening fallback early (before 29 Jan), if L1 is not working by G3.
6. Benchmark on set R trimmed: D only on the stair and cup cases.
7. **Do not cut**: the four tasks at Must level, Stateflow sequencing, EKF final numbers (NFR-03), the AI usage record and documented AI loops (Gen AI = 20 points and touches README and video), the video.

## 6. Deliverables track (Gen AI and video, about 50 of 100 points)

| When | What |
|---|---|
| G0 | Action-log hook live: every agent action recorded, so DEL-03 is built up continuously, not reconstructed at the end |
| Each gate | Gate report saved to `docs/gates/Gx.md`; doubles as raw material for the README and the "how Gen AI was used" section |
| From G4 | RL reward iterations logged as `reward version -> metric change` (DEL-04 loop 1); controller tuning iterations (loop 2); Reviewer findings with the fix (loop 3) |
| G5 | Video storyboard agreed with Mauro; README draft with structure and approach |
| G6 to G7 | Video shots recorded from the frozen model (Mechanics Explorer / Simulink 3D Animation), screen captures of the agents at work |
| G8 | Final edit, captions, upload with the tag in the title, submission form |

## 7. Answers (agreed with Mauro, 2026-12-10)

Mauro agreed the plan as proposed, so the assumptions above stand:
1. Holidays: reduced work 24 Dec to 1 Jan, G1 before Christmas, G2 on 8 Jan.
2. Gate reviews on Fridays (G1 on Wed 23 Dec), at most one gate per week.
3. Fun-task fallback review on Fri 29 Jan (G4), switch to door opening if L2 is below 50 % on set N.
4. Feature freeze on Fri 12 Feb.
5. Compute: 8 cores / 16 GB RAM, 4 `parsim` workers (section 4). Parallel Computing Toolbox to be installed before G0.
