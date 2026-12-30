# Control architecture: state of the art and proposal (draft for discussion, 2026-12-06)

> **Status, 30 December 2026: decided and built, kept as the reasoning behind the design.** What differs from the text below:
> - Controller W is the SRBD MPC (100 Hz) with a **force-level** QP (500 Hz), not a joint-space inverse-dynamics QP. The arm has its own task controller and is not in the QP.
> - The four questions of section 4 are settled: torque command with a joint PD, EKF for final results, stairs measured by the scan, water as a single pendulum.
> - The RL residual on the cup is not started. A learned controller for the legs on the stairs is in progress (`docs/design/rl-stairs.md`).
> - How the controller works today: `docs/handoff.md`.

## 1. State-of-the-art families for legged manipulators

| Family | Idea | Examples | Fit for us |
|---|---|---|---|
| A. Decoupled | Separate leg and arm controllers; arm wrench = disturbance for legs, base motion = disturbance for arm | Raibert/heuristic gaits + arm IK; earlier challenge entries | Baseline only |
| B. SRBD convex MPC + whole-body QP | Single-rigid-body MPC plans contact forces (fast convex QP), a whole-body inverse-dynamics QP maps tasks to torques. Arm included as feedforward wrench/mass | MIT Cheetah 3 / Mini Cheetah (Di Carlo 2018, Kim 2019); ALMA on ANYmal (Bellicoso 2019) | Strong, Simulink-feasible |
| C. Centroidal / unified MPC + WBC | MPC on centroidal dynamics + full kinematics, arm and legs in one optimisation, QP-based WBC tracks it | Sleiman et al. 2021 (ANYmal + arm, OCS2) | State of the art model-based; nonlinear MPC is heavy in Simulink |
| D. Whole-body torque-level MPC | Full inverse dynamics inside MPC, no separate WBC | Molnar et al. 2025, ETH (B2 + Z1, 80 Hz, Fatrop) arXiv 2511.19709 | Research frontier; too slow for Simulink in-loop |
| E. End-to-end RL | One policy for legs + arm | Fu et al. 2022 "Deep Whole-Body Control"; UMI-on-Legs 2024; MLM 2025 (arXiv 2508.10538); unified-policy 2025 (arXiv 2507.04229) | Rejected (compute, risk, depth score) |
| F. Hybrid model-based + learned | Model-based planner/MPC + learned tracking or residual | DTC, Jenelten et al. 2024 (Sci. Robotics) | Our RL residual fits here |

## 2. Task-specific ideas
- **Cup of water ("waiter motion problem")**: to avoid slosh the cup should be tilted so its axis aligns with the specific force (g - a), not kept level. Model water as an equivalent pendulum/spring-mass slosh model.
- **Stairs**: footstep planning on an elevation map. The 360-degree scan can build that map (task synergy).
- **Scan**: body/arm-mounted lidar or depth camera; whole-body yaw + arm sweep.

## 3. Proposed layered architecture (family B + F, with A as baseline)
| Layer | Rate | Owner agent | Output |
|---|---|---|---|
| Mission (Stateflow) | event / ~10 Hz | Mission | task mode, goals |
| Perception + mapping (scan -> elevation map) | ~10 Hz | Planning (or Perception) | stair/terrain map |
| Planning: gait schedule, footholds, base path, cup reference (waiter tilt), scan motion | 10-50 Hz | Planning | references |
| SRBD convex MPC (arm wrench feedforward) | 50-100 Hz | Whole-body control | contact forces, base trajectory |
| Whole-body QP inverse dynamics (contacts, friction cones, torque limits, base, swing feet, cup pose, posture) | 250-1000 Hz | Whole-body control | joint torques |
| RL residual on cup task | 50-100 Hz | Whole-body control / RL | corrections |
| Actuators + plant (Simscape Multibody) | continuous | Plant | measured states |
| State estimation (ground truth first, EKF later) | 500-1000 Hz | Estimation | base pose/vel, contacts |

Tools: MPC Toolbox / quadprog / mpcActiveSetSolver (codegen-able), Robotics System Toolbox rigidBodyTree dynamics (massMatrix, velocityProduct, gravityTorque, geometricJacobian), Stateflow, Simscape Multibody, RL Toolbox.

## 4. Open questions
1. Torque-controlled joints (needed for WBC) vs position-controlled.
2. Ground-truth state vs estimator.
3. Stairs known a priori vs perceived from the scan.
4. Water model fidelity.

## 5. Data flow, layer by layer (clarified 2026-12-06)
1. **Perception/mapping**: scan -> elevation map -> foothold feasibility (flat treads, away from edges). No explicit "stair classifier" needed.
2. **Planning** (three sub-parts):
   - Body path: base pose/velocity reference up the stairs (from map + mission goal).
   - Gait scheduler: phase clock, gait type chosen by mode (trot on flat, static walk/crawl on stairs with cup). Gives the contact schedule over the MPC horizon. Fixed, not optimised (keeps MPC convex).
   - Foothold planner: per step, Raibert/capture-point heuristic (hip projection + T_st/2 * v + k(v - v_des)), projected to nearest safe cell of the map, height from map; swing trajectory spline clearing the stair edge.
   - Cup reference: world-frame position + orientation, orientation from the "waiter" condition (cup axis aligned with g - a_cup).
3. **SRBD MPC**: decision variables = ground reaction forces of stance feet over the horizon. Tracks body pose/twist. Footholds and contact schedule are inputs. Arm + cup + water enter as a known/estimated external wrench and CoM offset (feedforward). Does NOT solve cup forces.
4. **Whole-body QP**: variables = generalized accelerations, contact forces, joint torques. Hard constraints: floating-base dynamics, stance feet fixed, friction cones, torque limits. Tasks: track MPC forces, base motion, swing feet, cup pose (6D operational-space PD), posture, effort. Priority of cup vs base orientation is a design choice (letting the body tilt help the cup). Output: joint torques (+ optional joint PD).
5. **RL residual**: corrects the cup reference (pose/acceleration) to handle what the model misses: slosh dynamics, foot touchdown impacts, model error. Observations: cup IMU, gait phase, time to touchdown, recent history. Reward: slosh/spill + tracking + smoothness. Pushes etc. are handled by MPC/QP feedback.
6. **Estimation**: feeds every layer (ground truth first).
7. **Stateflow**: switches gait type, references and task weights per mission phase.

### Correction (2026-12-06): RL residual placement
The residual runs BEFORE the MPC and the whole-body QP, between planning and control: planner cup reference -> RL residual adds correction -> corrected cup reference goes to both the MPC (arm/cup feedforward wrench) and the QP (cup task). Runs at 50-100 Hz, held (or interpolated) for the faster QP. Training-deployment gap to watch: in the reduced training model only the arm executes the cup task, while in the full system the QP may also tilt the body.
