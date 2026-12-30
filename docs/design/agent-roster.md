# Agent roster v2 (2026-12-06, after architecture discussion)

> Note, 30 December 2026: the roles are taken in turn by one or a few Claude Code sessions, each working on one topic in its own thread. RL (agent 5) now trains the legs for the stairs in MuJoCo and PyTorch, not the cup residual: `docs/design/rl-stairs.md`.

Workflow: AI builds, Mauro reviews. Agents edit files and run simulations freely; commits/pushes need Mauro's OK. Stage gates: tests pass + Mauro review. Every agent action logged by a hook (AI usage record).

| # | Agent | Owns | Main tools | Edits? |
|---|---|---|---|---|
| 0 | Orchestrator (main Claude Code session) | Plan, task split, interface contracts, stage gates, asks for commits | all | yes |
| 1 | Plant & environment | Robot import (CAD/URDF -> Simscape Multibody), torque actuators, sensors (IMU, encoders, foot contact, lidar/depth), contact, stairs, cup + slosh model, ground-truth state bus. Later: state estimator (EKF) | Simscape Multibody, Robotics System Toolbox | yes |
| 2 | Perception & mapping | 360 scan processing, point cloud -> elevation map -> foothold feasibility map | Lidar, Computer Vision, Navigation Toolboxes | yes |
| 3 | Motion planning | Body path, gait scheduler, foothold planner, swing trajectories, cup reference (waiter tilt), scan motion | Robotics System, Navigation | yes |
| 4 | Whole-body control | Decoupled baseline first, then SRBD MPC + whole-body QP (rigidBodyTree dynamics, QP solvers) | MPC, Optimization, Robotics System, Simulink Control Design | yes |
| 5 | Learning (RL) | Reduced training model, Claude-designed reward loop, residual policy training, integration | RL, Deep Learning, Parallel Computing | yes |
| 6 | Mission (Stateflow) | Task sequence, mode switching (gait type, references, QP task weights) | Stateflow | yes |
| 7 | Test & verification | Requirements, Simulink Test cases, metrics (cup tilt, slosh, stair success, scan coverage), regression runs, baseline vs WBC vs WBC+RL benchmark | Simulink Test, Requirements Toolbox | tests only |
| 8 | Reviewer | Design critique, Model Advisor / Simulink Check, interface-contract compliance | Simulink Check | no |
| 9 | Docs & AI usage | README, AI_USAGE.md, figures, video assets | Report Generator | docs only |

Changes from v1: limb split replaced by layer split; locomotion + manipulator controls merged into Whole-body control; new Perception, Motion planning and Learning agents; estimation folded into Plant (ground truth first).
