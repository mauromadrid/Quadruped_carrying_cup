# Fun task: options and table tennis feasibility (draft for discussion, 2026-12-07)

> **Status, 30 December 2026: table tennis was chosen and works, kept as the reasoning.** Level L1 (keep-up, standing) and L2 (200 of 200 returns) pass their Must. L3 without steps: 59 of 80 balls up to 0.5 m to the side. L4: any aim point on the far half, landing 13 cm (median) from it. See `docs/design/table-tennis-mission.md` and `docs/design/table-tennis-spin.md`.

## 1. Table tennis: is it feasible on B2 + Z1?

**Short answer: yes for a scoped version (returning balls from a launcher with a short punch-block stroke), no for real table tennis (smashes, topspin, fast rallies).**

### 1.1 The hard limit is the Z1 arm speed
- Z1: every joint max **180 deg/s (pi rad/s)**, 740 mm reach, 2 kg payload (Weston Robot docs).
- That gives a paddle speed of roughly **2 to 3 m/s** from the arm alone (our estimate, to confirm with the URDF Jacobian). Body motion (pitch, yaw, a lunge) can add some.
- For comparison: ETH's ANYmal badminton robot reaches about 11 to 12 m/s swings; normal table tennis shots are 5 to 10 m/s ball speed.

### 1.2 Can a slow arm still return the ball? (quick ball-flight check)
Point-mass ball with quadratic drag, no spin, paddle about 1 m high at our table end, ball must clear the net by 2 cm and land in the far half:
- Outgoing ball speed needed: **at least about 4 to 4.5 m/s**, at 25 to 50 deg up.
- Block return: v_out ~ e * v_in + (1 + e) * v_paddle, with e ~ 0.8 for rubber. An incoming 5 m/s ball plus a 1.5 m/s punch gives about 6.7 m/s: enough.
- So the scoped version works against a **slow to medium launcher (about 4 to 7 m/s, little spin)**.

### 1.3 Other feasibility points
| Topic | Assessment |
|---|---|
| Height | B2 body + Z1 on top puts the paddle comfortably at table height (0.76 m) and above. |
| Perception | The wrist depth camera is too slow for a 40 mm ball at 6 m/s. RAI's Spot used two external 165 fps cameras; ETH used a 60 Hz stereo camera with 60-160 ms delay and an EKF. **Proposal:** a body-mounted high-rate stereo camera, simulated as noisy 3D detections at 100 Hz with 30-60 ms latency, plus a ball EKF (drag model). |
| Ball physics | Do not use Simscape contact for a 2.7 g ball at 6 m/s (tiny time steps). Ball flight, table bounce and paddle impact as an analytic event model in a MATLAB Function block; Simscape only for the robot. |
| Control fit | Very good: RAI Institute's 2026 Spot table tennis uses whole-body MPC + whole-body QP, the same family as our core. Strike = a time-and-pose constraint on the paddle in the QP/MPC; base stays in 4-leg stance with small sidesteps. |
| Balance | Arm swing reaction on a 60 kg body is small; easy compared with the cup on stairs. |
| Gripper | Gripper picks up a paddle (welded once grasped, same as the cup). |
| Novelty | No previous challenge entry did it; not the first legged table tennis (RAI Spot 2026), so we cite it and position ours as "same idea on an open B2 + Z1 model, in Simulink". |
| Video | Strongest option for the video score. |
| Effort | About 3 to 4 weeks of agent work: ball sim, ball EKF and prediction, strike planner (intercept point, paddle normal and velocity for a target landing spot), arm/QP strike task, Stateflow (wait, track, hit, recover). Risk medium. |

### 1.4 Difficulty ladder (each level is a complete demo, so a failed level still leaves a working result)
| Level | Task | Main metric |
|---|---|---|
| L1 | Paddle keep-up: bounce the ball on the paddle while standing (then while walking) | Consecutive bounces |
| L2 | Block returns from a launcher, robot standing still, balls aimed at the paddle area | Return rate onto the far half |
| L3 | Footwork: launcher varies the line by +-0.5 m, robot sidesteps to intercept | Return rate |
| L4 | Aim: return to a target zone (left/right half) chosen by Stateflow | Hit rate in the target zone |
| Stretch | Robot vs robot rally (two copies of the model) | Rally length |

Proposed requirements if chosen: FUN-01 L2 return rate >= 70 % on set R (launcher speed 4-6 m/s, +-10 cm), Should >= 85 %; FUN-02 L1 >= 20 consecutive bounces; FUN-03 L3 return rate >= 50 %; FUN-04 L4 target hit rate reported.

## 2. Other ideas

| Idea | Fit with the rest of the project | Fun / video | Real-world angle | Risk |
|---|---|---|---|---|
| **A. Table tennis (scoped, above)** | Reuses MPC + QP, Stateflow, gripper; new ball sim and fast perception | Very high | Medium (dynamic manipulation, fast perception) | Medium |
| B. Pour the water into a glass at the top of the stairs | Direct sequel of the cup task, reuses slosh model and waiter planning | High | High (service robot) | Medium-high: needs a simplified pouring-flow model |
| C. Open a door at the top of the stairs (lever handle) | Uses wrist camera and whole-body force control; fits the "go upstairs" story | Medium | Very high (inspection, rescue) | Medium |
| D. Fetch: find an object in the 360 scan, pick it up, bring it back | Reuses scan, map, pickup | Medium | High (search and rescue) | Low, but lowest novelty |
| E. Throw a ball into a bin found by the scan | Uses scan + whole-body throw | High | Low | Medium; Z1 speed limits throws to about 1 m |

## 3. Recommendation
Table tennis, scoped to the L1-L4 ladder, with L2 as the Must. It is the most memorable for the video and the novelty score, the RAI result shows our MPC + QP architecture is the right tool for it, and the ladder protects the schedule. If you prefer something safer and closer to the stairs story, door opening (C) is the best alternative.

## 4. Body stereo camera: cost and stair benefits (2026-12-10)

| Camera | Role | Price (approx.) | Notes |
|---|---|---|---|
| RealSense D405 (wrist, already planned class) | Close-range grasping | ~430 EUR ex VAT | Global shutter, 90 fps depth, 7 cm to ~0.5 m sweet spot |
| OAK-D Pro W (proposed body camera) | Ball tracking, stairs, VIO | ~530 USD | Global-shutter OV9282 stereo pair, 75 mm baseline, 150 deg FOV, 9-axis IMU, USB3 |
| ZED X Mini (high-end option) | Same | ~1,500-1,700 EUR + Jetson GMSL2 capture | Global shutter, 120 fps at 960x600, 50 mm baseline, 200 Hz IMU |

Both are small next to the cost of a B2 + Z1. In simulation the real cost is model work and compute, not money.

Benefits on stairs:
1. Dense, high-rate depth of the next 2-3 nosings during the climb, so footholds are corrected live instead of relying only on the pre-climb lidar map (helps STR-04/05).
2. Descending: the body pitches nose-down (about 31 deg on 17/28 stairs), so a forward camera naturally looks down the flight at the treads below.
3. Visual-inertial odometry into the EKF, which we now require for the final numbers (NFR-03): less drift, map and robot stay aligned.
4. Frees the wrist camera: no "look-at" task competing with the cup task in the whole-body QP, which simplifies the cup controller.
5. Redundancy where lidar is weak (near range, glass, dark surfaces).

Costs: one more sensor model (depth by ray-casting against the scene geometry plus a noise model; ball detections as noisy, delayed 3D points), front face shared with the front lidar (camera above it, below the arm mount), arm/paddle can occlude it. Minimum depth about 20-70 cm, so the wrist camera stays for grasping.

Sources: D405 price https://befr.rs-online.com/web/p/depth-cameras/2650902 ; OAK-D Pro W https://shop.luxonis.com/products/oak-d-pro-w and https://docs.luxonis.com/hardware/products/OAK-D%20Pro%20W ; ZED X Mini https://openelab.io/da/products/stereolabs-zed-x-mini-camera

## Sources
- Z1 specs (joint speed 180 deg/s, reach, payload): https://westonrobot.github.io/docs-legacy/robot_user_guide/unitree/z1.html
- RAI Institute, Spot table tennis (whole-body MPC + QP, 165 fps external cameras, 90 % return on hardware): https://rai-inst.com/wp-content/uploads/2026/08/Spot_Table_Tennis-3-1.pdf
- ETH, Learning coordinated badminton skills for legged manipulators (ANYmal + DynaArm, 60 Hz stereo, EKF): https://arxiv.org/html/2505.22974v2
- MIT ping-pong robot (2025): https://news.mit.edu/2025/ping-pong-bot-returns-shots-high-speed-precision-0508
