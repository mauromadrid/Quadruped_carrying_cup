# Requirements and success metrics (v1.0, agreed 2026-12-10)

Status: **agreed v1.0** (2026-12-10), levels unchanged except SCN-01 (2026-12-12). Changes go through `reference/decisions.md`. Notes on the present state added 2026-12-30; results are in `README.md` and `docs/handoff.md`.
Owner after agreement: Test & verification agent (authors these in Requirements Toolbox, links each to a Simulink Test case and to the model blocks that implement it).

## 0. How to read this

- **Levels.** **Must** = stage gate, a failing Must blocks the stage. **Should** = target we tune towards and report. **Stretch** = only if time allows.
- **Hypotheses are not requirements.** Claims like "WBC beats the decoupled baseline" are results to report (section 8), never pass/fail gates, so an honest negative result does not fail the suite.
- **Every metric is computed by one shared, unit-tested MATLAB function** (`+metrics` package) from logged signals, so the test suite, the RL reward and the README tables all use the same definition.
- **Verification method codes:** `SIM` = Simulink Test case with assessments on one run; `MC` = Simulink Test iterations over the randomised set (section 1.3), reported as a rate; `UNIT` = MATLAB unit test; `ANA` = analysis script; `INSP` = inspection / checklist.

## 1. Common test conditions

### 1.1 Environments
| ID | Environment | Description |
|---|---|---|
| ENV-FLAT | Flat arena | 10 x 10 m floor, a few boxes and one wall, for the scan and flat-ground tests |
| ENV-S17 | Main stairs | One straight flight, **6 risers of 17 cm, treads 28 cm** (slope 31 deg), 1.2 m width, 1.5 m landings top and bottom |
| ENV-S20 | Hard stairs | Same, **20 cm risers, 22 cm treads** (slope 42 deg) |
| ENV-MISSION | Mission course | Flat arena + ENV-S17 + cup pedestal + fun-task area (layout set once the fun task is chosen) |

### 1.2 Nominal conditions (set N)
Ground-truth state feedback, no sensor noise, foot friction mu = 0.6, design payload (cup below), robot starts standing 1 m before the first riser, facing it.

### 1.3 Randomised conditions (set R, used by every `MC` test)
20 seeds, fixed and stored in the repo. Per seed: mu uniform in [0.4, 0.9]; each riser +-1 cm, each tread +-2 cm (independently, so stairs are slightly uneven); payload mass +-20 %; start pose +-5 cm, +-5 deg yaw; sensor noise on (IMU, encoders, lidar range noise per L2 datasheet). Seeds are the same for every controller in the benchmark.

### 1.4 The cup (design payload)
Cylinder, 8 cm inner diameter, 10 cm tall, **8 cm of water (0.40 L, 0.40 kg)**, cup mass 0.10 kg, so **0.5 kg total** (matches the arm-mount design payload). Freeboard 2 cm.
Water: first-mode equivalent pendulum (cylindrical tank). For this geometry the first slosh mode is about **3.4 Hz** (omega^2 = g * 1.841/R * tanh(1.841 h/R)), with low damping (zeta about 0.01 to 0.05). Trot frequencies are 1.5 to 2.5 Hz and touchdown impacts are broadband, so slosh will be excited and has to be actively managed. Fidelity choice still open (see robot-model-options.md).

### 1.5 Failure definitions (used everywhere)
- **Fall:** any non-foot link of the legs or body touches the ground or stairs, or base roll > 30 deg, or base pitch more than 30 deg away from the local stair slope, or base height < 50 % of nominal standing height above the local terrain.
- **Spill:** water surface rise at the cup wall >= freeboard (2 cm), from the slosh model. A static tilt of 26.6 deg already spills with this geometry.
- **Run success:** reaches the goal (all four feet on the target landing, or the task's goal state) within the time limit, with no fall and no spill.

## 2. Task 1: 360-degree scan

| ID | Requirement | Metric | Must | Should | Method |
|---|---|---|---|---|---|
| SCN-01 | The robot scans its full surroundings from a standing pose | Coverage: observed 5 cm ground cells / ground-truth cells in the ring 0.5 to 4 m (changed from 5 m on 2026-12-12, see decision log; cells hidden by *environment* obstacles from body centre are excluded; cells hidden by the robot's *own* body and arm count against us) | >= 95 % | >= 98 % | SIM (ENV-FLAT), MC |
| SCN-02 | Near-field coverage for footholds | Same metric, ring from robot footprint + 0.1 m to 0.5 m | >= 80 % | >= 90 % | SIM, MC |
| SCN-03 | Scan is fast | Time from scan start to map ready | <= 10 s | <= 5 s | SIM |
| SCN-04 | Elevation map is accurate | RMSE of map height vs ground truth, treads of ENV-S17, within 3 m | <= 3 cm | <= 1.5 cm | SIM, MC |
| SCN-05 | Stair geometry is recovered | Error of each riser height / tread depth / nosing position estimate | <= 2 / 3 / 3 cm | <= 1 / 1.5 / 1.5 cm | SIM, MC |
| SCN-06 | Robot stays put during the scan | Foot slip and base drift during scan | < 2 cm, no fall | < 1 cm | SIM |
| SCN-07 | The map is reused | Stair map from the scan is the one the foothold planner uses (no ground-truth stairs in the planner) | Should | Must for final results | INSP |

## 3. Task 2: stairs, up and down (no cup)

| ID | Requirement | Metric | Must | Should | Method |
|---|---|---|---|---|---|
| STR-01 | Climbs the main stairs | Success rate, ascend ENV-S17, set R | >= 90 % (18/20) | 100 % | MC |
| STR-02 | Descends the main stairs | Success rate, descend ENV-S17, set R | >= 90 % | 100 % | MC |
| STR-03 | Climbs and descends the hard stairs | Success rate, ENV-S20, set R | >= 70 % | >= 90 % | MC |
| STR-04 | Safe footholds | Distance from foot contact centre to tread nosing / to riser | >= 4 cm / >= 2 cm | >= 6 / 3 cm | SIM (Test Assessment) |
| STR-05 | Clean swings | Swing-foot collisions with a riser or nosing per flight (not measured yet: the plant's counter is a constant) | <= 2 | 0 | SIM, MC |
| STR-06 | No slipping | Foot slip during stance; friction-cone use (tangential / mu*normal) | < 2 cm; <= 1.0 | < 1 cm; <= 0.8 | SIM, MC |
| STR-07 | Actuator margins | Peak joint torque / effort limit; joint velocity / limit; joint position limit hits | <= 95 %, <= 100 %, 0 | <= 80 %, <= 80 %, 0 | SIM, MC |
| STR-08 | Body attitude | Base roll; base pitch minus stair slope | <= 10 deg; <= 15 deg | <= 5; <= 8 deg | SIM |
| STR-09 | Pace | Mean time per riser (ascend / descend) | <= 4 s | <= 2 s | SIM |
| STR-10 | Arm stays clear | Arm or gripper contact with stairs (not measured yet: the plant's flag is a constant) | 0 | 0 | SIM |

## 4. Task 3: holding a cup of water on the stairs

Run on the same stairs and seeds, with the cup held by the arm. Up **and** down.

| ID | Requirement | Metric | Must | Should | Method |
|---|---|---|---|---|---|
| CUP-01 | Climbs with the cup without spilling | Success rate (incl. no spill), ascend ENV-S17, set R | >= 90 % | 100 % | MC |
| CUP-02 | Descends with the cup without spilling | Same, descend ENV-S17 | >= 90 % | 100 % | MC |
| CUP-03 | Hard stairs with cup | Same, ENV-S20 | Should only | >= 70 % | MC |
| CUP-04 | Spill margin | 1 - (max wall rise / freeboard), worst run | > 0 | >= 0.5 | SIM, MC |
| CUP-05 | Cup orientation | "Waiter error": angle between cup axis and specific force (g - a) at the cup, force low-passed at 15 Hz; RMS / max | <= 5 / 15 deg | <= 2 / 8 deg | SIM, MC |
| CUP-06 | Cup stays on its path | Cup position error vs planned cup reference, RMS | <= 5 cm | <= 2 cm | SIM |
| CUP-07 | Slosh energy (benchmark metric, also RL reward term) | Integral of slosh-mode energy over the flight, normalised by flight time | report | report | SIM, MC |
| CUP-08 | Picks up the cup | Cup grasped from a pedestal using the wrist camera, then welded; grasp success rate on set R (pedestal pose +-5 cm, +-15 deg yaw), no spill during pickup | >= 90 % in the final mission | 100 % | SIM, MC |
| CUP-09 | Push recovery with cup (flat) | 50 N lateral push for 0.2 s on the body while walking with the cup: no fall, no spill | Should | yes | SIM |

Note: CUP-05 measures alignment with g - a rather than "level with gravity", because the planner tilts the cup on purpose (waiter motion). Tilt relative to gravity is still logged and plotted.

## 5. Task 4: table tennis (agreed 2026-12-07..10, fallback: door opening)

Scoped version: return balls from a launcher with a short punch stroke. Ball physics analytic (MATLAB Function block), ball tracked by a body-mounted stereo camera simulated as noisy, delayed 3D detections. Paddle picked up by the gripper and welded. Details: design/fun-task-options.md.

| ID | Requirement | Metric | Must | Should | Method |
|---|---|---|---|---|---|
| FUN-01 | Keep-up (L1) | Consecutive bounces on the paddle, standing | >= 20 | >= 50, also while walking | SIM, MC |
| FUN-02 | Standing returns (L2) | Return rate onto the far half, launcher 4-6 m/s, +-10 cm aim, set R | >= 70 % | >= 85 % | MC |
| FUN-03 | Footwork (L3) | Return rate with launcher line varied +-0.5 m | Should | >= 50 % | MC |
| FUN-04 | Aiming (L4) | Hit rate in a target half chosen by Stateflow | Stretch | report | MC |
| FUN-05 | Ball estimation | Predicted ball position error at the strike time, 100 ms before strike | <= 5 cm | <= 2 cm | SIM, MC |
| FUN-06 | Balance during strokes | No fall, no foot slip > 2 cm during a 20-ball sequence | yes | | SIM |
| FUN-07 | Fallback trigger | If L2 is below 50 % by the fallback review date, switch to door opening | review | | INSP |

## 6. Mission sequencing (Stateflow)

| ID | Requirement | Metric | Must | Should | Method |
|---|---|---|---|---|---|
| MIS-01 | Full mission runs end to end with no manual input: scan, approach, (pick cup), climb with cup, fun task, descend (as built since 2026-12-28 the fun task comes after the descent: the table does not fit on the top landing; proposed in the decision log) | Success rate on ENV-MISSION, set R | >= 80 % | >= 95 % | MC |
| MIS-02 | Mission time | Simulated time for the full mission | <= 5 min | <= 3 min | SIM |
| MIS-03 | Smooth mode switches | At every transition: jump in commanded joint torque; base velocity transient | <= 20 % of effort limit; no fall | <= 10 % | SIM |
| MIS-04 | Fault handling: poor map | Injected map-confidence drop before a flight leads to re-scan, not to climbing blind | handled | handled | SIM (fault injection) |
| MIS-05 | Fault handling: cup at risk | Spill margin below 0.3 leads to slow-down / pause until the slosh settles | Should | handled | SIM (fault injection) |
| MIS-06 | Chart coverage | Decision coverage of the Stateflow chart across the suite (Simulink Coverage) | >= 90 % | 100 % | SIM + coverage |

## 7. Non-functional requirements (realism, reproducibility, quality)

| ID | Requirement | Must | Should | Method |
|---|---|---|---|---|
| NFR-01 | Plant uses B2/Z1 URDF inertials and datasheet torque/speed limits, with a motor model (torque-speed curve, armature, friction) | yes | | UNIT, INSP |
| NFR-02 | Model checks: total mass and CoM match the URDF; standing torques match `gravityTorque` within 2 %; joint sign conventions match between Simscape and rigidBodyTree | yes | | UNIT |
| NFR-03 | State estimation: final reported results use the EKF with sensor noise (agreed 2026-12-07); ground truth used during development and as a reference column | EKF + noise for final numbers; EKF success rates within 10 points of GT | within 5 points | MC |
| NFR-04 | Real-time feasibility of the controller (generated code / MEX on Mauro's CPU): MPC solve time at 95th percentile; WBC QP solve time | <= 10 ms; <= 2 ms | <= 5 ms; <= 1 ms | ANA |
| NFR-05 | Simulation speed so the suite stays usable: full model real-time factor | >= 0.05 | >= 0.2 | ANA |
| NFR-06 | Suite run time: smoke suite (set N, one run per task) / full MC suite | <= 30 min / overnight (<= 10 h) | | ANA |
| NFR-07 | Reproducibility: one command from a clean clone (R2026a) regenerates every results table and figure in the README, with fixed seeds | yes | | INSP |
| NFR-08 | Traceability: every Must/Should requirement linked to at least one test and one implementing block/file (Requirements Toolbox traceability matrix exported to the repo) | 100 % | | ANA |
| NFR-09 | Model quality: Simulink Check / Model Advisor on controller models, no high-severity findings; MATLAB Code Analyzer clean on `+metrics` and controllers | yes | | ANA |
| NFR-10 | Every metric function has unit tests against hand-computed cases | yes | | UNIT |

## 8. Benchmark (reported, not gated)

Three controllers on identical seeds and environments: **D** (decoupled baseline), **W** (SRBD MPC + whole-body QP), **W+RL** (W with the RL cup residual).

Reported table per controller: success rates (STR-01..03, CUP-01..03), spill margin, waiter error, slosh energy, cup position error, foot slip, peak torque ratio, time per riser, solve times.

Hypotheses we expect to test (and report honestly either way):
- H1: W raises cup success and spill margin over D on ENV-S17 descending (the hardest cup case).
- H2: W+RL lowers slosh energy by >= 20 % vs W with no loss in stair success.
- H3: Training-to-deployment gap of the RL residual (reduced model vs full system) is small: slosh-energy gain on the full system is at least half the gain seen in the reduced training model.

External reference point: arXiv 2605.31343 (B2 + Z1, 17 cm stairs with the arm moving), quoted for context only, since conditions differ.

## 9. Deliverables and Gen AI (challenge scoring)

| ID | Requirement | Must | Method |
|---|---|---|---|
| DEL-01 | Public GitHub repo, English; README covers title, problem, approach, how MATLAB/Simulink and Gen AI were used, structure, key results (benchmark table) | yes | INSP |
| DEL-02 | Video 3 to 5 min (hard cap 6), intro, Simulink demo, Gen AI demo; `#GlobalStudentChallenge2026` in the title | yes | INSP |
| DEL-03 | AI usage record: every component in the repo maps to the agent / tool that built it (from the action-log hook) | 100 % of components | ANA |
| DEL-04 | Documented AI loops with measured effect, at least: RL reward iterations (reward version -> metric change), controller tuning iterations, bug found by the Reviewer agent | >= 3 loops with before/after metrics | INSP |
| DEL-05 | Submitted before 5 March 2027, with a buffer | submission by 26 Feb 2027 (target since 2026-12-26: 22 Jan 2027) | INSP |
| DEL-06 | CAD licences credited (unitree_ros, BSD-3) | yes | INSP |

## 10. Mapping to the scoring

| Criterion (points) | Requirements that earn it |
|---|---|
| Depth of solution (20) | STR, CUP, NFR-04, NFR-08 (Requirements Toolbox + Simulink Test + Coverage + Check), section 8 benchmark |
| Gen AI usage (20) | DEL-03, DEL-04, RL reward loop (CUP-07, H2) |
| Real-world applicability (15) | Set R randomisation, NFR-01, NFR-03, NFR-04, CUP-09, real stair codes |
| Novelty (15) | Waiter-motion cup reference + RL residual (CUP-05, H2/H3), descending with a cup, fun task |
| Code/model/docs quality (15) | NFR-07..10, DEL-01 |
| Video (15) | DEL-02, plus the benchmark visuals (spill margin and slosh side by side) |

## 11. Open questions for Mauro

1. ~~Cup pickup~~ **Decided 2026-12-06:** the robot picks the cup up from a pedestal with the wrist camera (CUP-08, Must for the final mission). CUP-01..07 still start with the cup welded so they are independent of grasping.
2. **Strictness:** 20 seeds per test, Must >= 90 % on the main stairs, >= 70 % on the hard stairs. Too strict or too loose?
3. ~~Scan radius 5 m~~ **Changed 2026-12-12:** 4 m (SCN-01).
4. **Decided 2026-12-07:** EKF with sensor noise is required for the final reported numbers (NFR-03).
5. **Decided 2026-12-07:** 6-riser flights (easy to change later).
6. **Decided 2026-12-10:** fun task = scoped table tennis (section 5), door opening as fallback.
