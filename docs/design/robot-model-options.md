# Robot model: candidates and proposal (draft for discussion, 2026-12-06)

> **Status, 30 December 2026: decided and built (B2 + Z1), kept as the reasoning.** As built: 80.3 kg with the lidars, not the 60 kg of the data sheet; arm mount at [0.05 0 0.088] m in `base_link`; two L2 lidars tilted 25 deg down, front and rear; stereo camera on the front of the lidar tower (28 deg up, 127 x 80 deg) for the ball; depth camera on the wrist for the cup. Details in `docs/reference/decisions.md`, 2026-12-10 to 2026-12-27.

## 1. What the model has to satisfy

| Need | Why |
|---|---|
| Licence allowing a public GitHub release with credit | Challenge IP warranty |
| Real mass, CoM and inertia per link, joint limits (position, velocity, effort) | SRBD MPC and whole-body QP use the model; sim must be believable |
| 12 leg DoF (abduction, hip, knee per leg) + 6 DoF arm + gripper | Stairs need 3D legs; cup needs 6D end-effector pose |
| Leg long enough for ~17 cm risers, torque margin with arm + cup | Standard stair (17 cm riser, 28 cm tread) is the test case |
| Arm mass small relative to the body | Cup task should not be dominated by fighting the arm's own weight |
| URDF with DAE/STL/STEP meshes | `smimport` (Simscape Multibody) and `importrobot` (rigidBodyTree) read URDF with those mesh formats; MJCF-only models need a conversion step |
| A place to mount a 360-degree sensor | Scan task |
| Recognisable, current platform | Real-world applicability (15 pts) and novelty (15 pts) |

## 2. Candidates

| Candidate | Source / licence | Body mass, torque | Stairs | Arm fit | Notes |
|---|---|---|---|---|---|
| **Unitree B2 + Z1** | `unitree_ros` b2_description + z1_description, BSD-3 | ~60 kg, ~360 Nm peak joint torque | Vendor spec: 20-25 cm continuous, 40 cm single step | Z1 ~4.5 kg (+0.7 kg gripper), under 10% of body mass, 740 mm reach | Same pairing as current research (ETH whole-body MPC 2025, arXiv 2511.19709; terrain-aware loco-manipulation 2026, arXiv 2605.31343, which climbs 17 cm stairs with the arm moving). We write the arm mount (one fixed joint). |
| Unitree Go2 + Z1 | `unitree_ros` / MuJoCo Menagerie, BSD-3 | ~15 kg, ~45 Nm max | 17 cm is near its limit, harder with an arm | Z1 is ~35% of body mass, long reach vs a 70 cm body: strong CoM shift | Cheaper sim? No: Simscape cost depends on DoF and contacts, not mass. Main appeal is popularity. |
| Unitree Aliengo + Z1 | `unitree_ros` aliengoZ1_description, BSD-3 | ~21.5 kg | No stair height in spec; legs ~0.25 + 0.25 m | Z1 ~25% of body mass | Only ready-made combined URDF. Older, discontinued platform. |
| ANYmal C + (our choice of arm) | ANYbotics anymal_c_simple_description / Menagerie, BSD-3 | ~50 kg | Good | Any arm, custom mount | Very credible research platform, but mixing vendors gains nothing over B2 + Z1. |
| Boston Dynamics Spot + arm | MuJoCo Menagerie, BSD-3 | ~32 kg | Good | Built-in arm | MJCF only (needs conversion to URDF/Simscape), and a brand-name commercial robot. |
| Solo-12 (ODRI) | Fully open hardware | ~2.5 kg | Too small for 17 cm stairs | No room for a useful arm | Reject. |
| MathWorks DDPG quadruped example | Already Simscape | Planar-ish legs (no abduction) | No | No arm | Reject as the robot; reuse its contact modelling ideas. |
| Earlier Sheffield entries | GitHub, licence to check | - | - | - | Reject: novelty bar we want to beat. |

## 3. Proposal

**Unitree B2 body + Unitree Z1 arm with gripper, both from `unitreerobotics/unitree_ros` (BSD-3-Clause), composed into one URDF (`b2z1.urdf`) with a fixed mount joint on the top plate, credited in the README.**

Reasons: torque and leg length margin for stairs with an arm and cup; arm light enough that the cup problem is about base motion and slosh, not arm weight; same URDF feeds Simscape (plant) and rigidBodyTree (controller model), so the "same URDF" rule for the RL reduced model holds; matches the platform of 2025-2026 loco-manipulation papers, which helps applicability and gives us published baselines to compare against.

Fallback: Go2 + Z1 (same pipeline, just swap the body description) if B2 turns out to have missing or bad inertial data.

## 4. Model pipeline (for the Plant agent)

1. Pull `b2_description` and `z1_description`, write `b2z1.urdf.xacro` -> `b2z1.urdf` with a fixed joint at the chosen mount point; strip `<transmission>`/`<gazebo>` tags (`smimport` ignores them); fix `package://` mesh paths.
2. Validate inertials (positive-definite, plausible totals vs vendor masses), joint limits, effort limits.
3. `importrobot` -> rigidBodyTree (controller model). `smimport` -> Simscape Multibody plant.
4. Plant additions: torque-input joints with saturation and a simple motor model (torque-speed limit, rotor inertia/armature, friction); joint encoders; base IMU; foot spheres + Spatial Contact Force against stairs; cup + slosh model on the gripper; 360-degree sensor.
5. Unit tests: model mass/CoM matches URDF, standing equilibrium torques match `gravityTorque`, joint sign conventions match between Simscape and rigidBodyTree.

## 5. Outcomes (agreed with Mauro, 2026-12-06)

1. Platform: **B2 + Z1** (Go2 + Z1 as a stretch goal: smaller, harder).
2. Arm mount: **forward** on the top plate. Position set by a mount-sweep script: CoM stays a margin X inside the support triangle in the worst case (descending stairs, three-leg support, arm fully extended forward, design payload). Design payload ~0.5 kg (cup of water), worst case 2 kg (Z1 rating). X chosen from the sweep results.
3. Sensors: **front + rear hemispherical lidars** (L2 class) + **depth camera on the Z1 wrist**. Confirm the layout with a lidar coverage study once the URDF is imported.
4. Cup: **welded** to the gripper once grasped.
5. Stairs: **17/28 cm** main case, **20/22 cm** hard case. Go **up and down**.

6. Plant fidelity: torque-commanded joints (effort limits, torque-speed curve, rotor inertia, friction; no motor electrics); sphere feet vs box stairs with Spatial Contact Force, friction ~0.7; single-pendulum water slosh model.

## 6. Sensor layout (discussion 2026-12-06)

- Agreed: lidar + depth camera on the Z1 wrist (angled forward-down, beside the gripper).
- Lidar placement options:
  - Single lidar on top: a Livox Mid-360 (360 x 59 deg, -7 to +52 deg) mounted upright at ~0.8 m sees the ground only beyond ~6.5 m; upside-down it sees the ground, but the body and the forward arm hide a ring around the robot (over 1 m ahead of the nose). Also competes with the arm for the top plate.
  - Single front lidar (Go2 style): good forward and near-ground view; the body hides roughly the rear half, so the 360 scan needs about a half-turn.
  - Front + rear hemispherical lidars (Unitree A2 style; ETH ANYmal mapping uses two hemispherical lidars or four depth cameras): near-complete 360 without turning, sees the ground close to the feet; leftover strips beside the body are filled by the wrist camera or a ~20 deg body yaw. **Proposed.**
- Sim: robotLidarPointCloudGenerator (Robotics System Toolbox, R2022a+, needs Computer Vision Toolbox, statistical model, no Unreal/GPU) against scenario meshes, so placements can be compared with a coverage study before committing.

## Sources
- unitree_ros (BSD-3, descriptions incl. b2, go2, aliengoZ1, z1): https://github.com/unitreerobotics/unitree_ros
- MuJoCo Menagerie licences: https://github.com/google-deepmind/mujoco_menagerie
- B2 specs: https://www.unitree.com/b2
- Go2 specs: https://westonrobot.github.io/docs-legacy/robot_user_guide/unitree/go2.html
- Z1 specs: https://westonrobot.github.io/docs-legacy/robot_user_guide/unitree/z1.html
- Aliengo specs: https://www.unitree.com/mobile/aliengo
- Simscape URDF import (DAE/STL/STEP meshes, unsupported tags): https://www.mathworks.com/help/sm/ug/urdf-import.html
- B2 + Z1 stairs with manipulation: https://arxiv.org/html/2605.31343
- Livox Mid-360 specs: https://www.livoxtech.com/mid-360/specs
- Unitree L2 specs: https://www.unitree.com/L2
- Unitree A2 front and rear lidars: https://dev.to/ytosko/unitree-unveils-a2-quadruped-robot-with-front-and-rear-lidar-for-enhanced-terrain-navigation-1iko
- ANYmal elevation mapping sensors: https://arxiv.org/abs/2204.12876
- robotLidarPointCloudGenerator: https://www.mathworks.com/help/robotics/ref/robotlidarpointcloudgenerator-system-object.html
