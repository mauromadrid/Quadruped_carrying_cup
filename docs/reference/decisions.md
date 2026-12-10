# Decision log

| Date | Decision | Status |
|---|---|---|
| 2026-12-06 | Build in Claude Code on Mauro's machine (MATLAB/Simulink Agentic Toolkits). Planning and design discussion in this Claude project. | Agreed |
| 2026-12-06 | AI builds everything; Mauro reviews and discusses results. Solo entry, agents fill all team roles. | Agreed |
| 2026-12-06 | Agents may edit files and run simulations freely; must ask before git commit/push. | Agreed |
| 2026-12-06 | Agent roster: under discussion. Open question: decoupled leg/arm control vs whole-body control. | Open |
| 2026-12-06 | Control direction: decoupled baseline first, then whole-body control (MPC + QP), then learned component, compared on same tests. | Agreed |
| 2026-12-06 | No full-body RL. RL is used for a scoped piece (lead candidate: residual cup-stabilisation policy on the arm), trained in Simulink with RL Toolbox + Parallel Computing Toolbox on a reduced arm-on-moving-base model driven by recorded body motion. Claude designs and iterates the rewards. MuJoCo Playground is an optional stretch (no Isaac Lab: GTX 1650 can't run Isaac Sim). | Agreed |
| 2026-12-06 | Mauro will install Parallel Computing Toolbox. | Agreed |
| 2026-12-06 | Control architecture: SRBD convex MPC + whole-body QP core, decoupled baseline, RL residual on cup reference (runs before MPC/QP). See design/control-architecture-options.md | Agreed |
| 2026-12-06 | Agent roster v2 (layer-based, 10 agents). See design/agent-roster.md | Agreed |
| 2026-12-06 | Planning order: robot model -> requirements/metrics -> interface contracts -> milestones -> tooling setup; fun task anytime | Agreed |
| 2026-12-06 | Robot: Unitree B2 body + Unitree Z1 arm with gripper, from unitreerobotics/unitree_ros (BSD-3-Clause), composed into one URDF. Go2 + Z1 is a stretch goal if time allows (harder because smaller). See design/robot-model-options.md | Agreed |
| 2026-12-06 | Arm mount: forward on the top plate. Exact position chosen by a static-stability check (worst case: arm fully extended forward with design payload, three-leg support in crawl gait), with margin, plus reach/occlusion checks. | Agreed (criterion details under discussion) |
| 2026-12-06 | 360-degree sensor: spinning lidar on the body as primary. Wrist depth camera optional, decided together with the fun task. | Leaning, open |
| 2026-12-06 | Cup is welded (locked) to the gripper once grasped. | Agreed |
| 2026-12-06 | Test stairs: 17 cm riser / 28 cm tread main case (CTE general-use, 2R+T = 62 cm), 20 cm riser / 22 cm tread hard case (CTE restricted-use limit). | Agreed |
| 2026-12-06 | Scope: also go DOWN stairs (same two stair cases). Stability worst case for the arm mount becomes descending (nose-down pitch moves CoM forward), three-leg support, arm extended, design payload. | Agreed |
| 2026-12-06 | Sensors (proposal): body spinning lidar for the 360 scan and localisation + depth camera on the Z1 wrist (angled forward-down, beside the gripper) for near-field footholds and looking over the top edge when descending. Stairs mapped before each flight (scan-then-climb); during cup carrying the camera is aimed with the spare DoFs (rotation about the cup axis, cup position, body yaw) as a low-priority look-at task in the WBC. | Proposed, open |
| 2026-12-06 | Sensors: lidar + depth camera on the Z1 wrist (wrist camera also expected to be needed for the fun task). Supersedes the "Proposed" sensor row above. | Agreed |
| 2026-12-06 | Lidar layout (proposal): two hemispherical lidars (Unitree L2 class, 360x96 deg, 0.05 m blind zone), on the front and rear faces of the body, tilted slightly down; front one below the arm mount. 360 scan without turning; side strips and arm-occluded sectors filled by the wrist camera or a small body yaw. Alternative: single front lidar + half-turn for the scan. To confirm with a coverage study (robotLidarPointCloudGenerator) once the URDF is in. | Proposed, open |
| 2026-12-06 | Lidar layout: two hemispherical lidars (L2 class) on the front and rear faces, tilted slightly down, front one below the arm mount. Supersedes the "Proposed" lidar row above. Confirm with a coverage study after URDF import. | Agreed |
| 2026-12-06 | Requirements and success metrics draft v0.1 (Must/Should/Stretch levels, shared `+metrics` functions, randomised 20-seed test set, cup 0.5 kg with 2 cm freeboard, benchmark hypotheses reported not gated). See design/requirements-and-metrics.md | Proposed, open |
| 2026-12-06 | Plant fidelity: joints torque-commanded with URDF effort limits + torque-speed curve, rotor inertia (armature) and joint friction, no motor electrics; feet = spheres vs box stairs with Spatial Contact Force, friction ~0.7 (slippery case later); water = single-pendulum slosh model, spill when surface tilt exceeds rim margin. | Agreed |
| 2026-12-06 | Cup pickup: the robot picks the cup up from a pedestal using the wrist camera (Must for the final mission). Cup stair tests start with the cup already welded so they do not depend on grasping. | Agreed |
| 2026-12-07 | Stair flights: 6 risers (easy to change later). | Agreed |
| 2026-12-07 | Final reported results use the state estimator (EKF) with sensor noise, not ground truth (NFR-03). | Agreed |
| 2026-12-07 | Scan coverage radius 5 m. | Agreed |
| 2026-12-10 | Fun task: scoped table tennis (return balls from a launcher; levels L1 keep-up, L2 standing returns = Must, L3 footwork, L4 aiming). Fallback if too hard: door opening at the top of the stairs. See design/fun-task-options.md and requirements FUN-01..07. | Agreed |
| 2026-12-10 | Sensors (proposal): add a forward-facing global-shutter stereo camera on the body (OAK-D Pro W class, modelled at about 100 Hz with latency) for ball tracking, also used for stair edges, visual-inertial odometry into the EKF, and frees the wrist camera from look-at duty during cup carrying. Wrist camera kept for grasping (cup, paddle). | Proposed, open |
| 2026-12-10 | Sensors: add a forward-facing global-shutter stereo camera on the body (OAK-D Pro W class, ~100 Hz with latency) for ball tracking, live stair-edge depth, visual-inertial odometry into the EKF; wrist camera kept for grasping; both lidars kept for the 360 map. Supersedes the "Proposed" stereo row above. | Agreed |
| 2026-12-10 | Requirements and success metrics v1.0 agreed (supersedes the v0.1 "Proposed" row). See design/requirements-and-metrics.md. Next: interface contracts. | Agreed |
| 2026-12-10 | Interface contracts draft v0.1: frames/units/indexing conventions, rates (WBC 1 kHz, MPC 100 Hz, planning + Mission 50 Hz, map 10 Hz), bus definitions per subsystem, GT-vs-EKF variant with identical RobotStateBus, single EeRefBus for all arm tasks, RL residual I/O, logging names for +metrics, compliance test and stubs. Open: hybrid torque+PD command, emulated VIO, rates, cup IMU slosh observer. See design/interface-contracts.md | Proposed, open |
