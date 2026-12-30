# MathWorks Global Student Challenge 2026: Project reference

Last checked: 5 Dec 2026. Sources at the bottom. Re-check the official page before submitting, since MathWorks can change the terms.

## 1. The project (Project Hub #29, "Quadruped Robot with a Manipulator")

**Task:** Build a Simulink model of a quadruped robot with a manipulator and design control algorithms so it can:
1. Scan its 360-degree surroundings
2. Go upstairs
3. Hold a cup of water while going upstairs
4. Do one more task we define (chosen 2026-12-10: table tennis)

**Suggested steps (from MathWorks):**
1. Model the robot in CAD and import it into Simscape
2. Add sensors and motors so every link can be commanded and measured
3. Write a Simulink controller for each task
4. Use Stateflow to chain the tasks into a sequence

**Motivation they give:** legged robots handle rough terrain, the arm extends use to construction, agriculture, forestry, inspection, patrol, home assistance, search and rescue.
**Skills listed:** robotics, control, image processing, manipulators, mobile robots, modelling and simulation. **Difficulty:** Master's level.
**Background they link:** "Quadruped Robot Locomotion Using DDPG Agent" (MathWorks doc example) and "Running Robot Model in Simscape" (File Exchange).

**Earlier submissions to this project (both Univ. of Sheffield, both older challenge years):**
- 2024: Raibert gait, FK/IK, GUI for mapping, Unreal Engine viz. github.com/Jwhitaker1/MathWork-Quadruped-UOS
- 2023: Raibert gait, arm, RRT* path planning, GUI. github.com/serenanatalija/Quadruped-with-Manipulator-and-Path-Planning
These are the bar to beat on novelty. Neither had a Gen AI angle.

## 2. Challenge-wide rules (2026 edition, theme: "Solving Engineered Systems Problems with Gen AI")

- **Who:** enrolled undergrad or grad students, 18+. Individuals or teams. One prize per team.
- **Registration deadline:** 5 March 2027
- **Submission deadline:** 5 March 2027
- **Winners announced:** 20 April 2027
- **Submission is frozen** once submitted (no edits until judging ends).
- Use only the registration/submission forms on the Global Student Challenge page (forms on project pages are not for this challenge).

**Deliverables**
1. **Public GitHub repo**, English code and docs. README or index.md must cover: title, problem statement, solution approach, **how MATLAB/Simulink and generative AI were used**, repo structure, key results.
2. **Video, 3 to 5 minutes** (over 6 minutes is not judged). Must include: intro to the problem, demo of how Simulink was used, **demo of how generative AI was used**. YouTube, tagged `#GlobalStudentChallenge2026` (the Terms say in the title, so put it in the title to be safe). Local language OK with English captions.
3. Submit via the form with the repo link and the video link.

## 3. Scoring (100 points)

| Criterion | Points |
|---|---|
| Depth of solution (effective use of MATLAB, Simulink, toolboxes/blocksets) | 20 |
| **Generative AI usage** | **20** |
| Real-world applicability | 15 |
| Novelty | 15 |
| Quality of code, models, documentation (clear, structured, reproducible) | 15 |
| Creativity and originality of the video | 15 |

**Tiebreakers:** depth, then real-world applicability, then novelty.
**Judges:** MathWorks engineers / application support engineers. Decisions final.

**Gen AI criterion details:** Any AI tool is allowed. Examples they name: MATLAB Copilot, Simulink Copilot, MATLAB Agentic Toolkit, Simulink Agentic Toolkit, MATLAB MCP Server, Claude Code, GitHub Copilot, Gemini CLI, Codex, Amp. Judges score "how meaningfully" Gen AI was used, and ask you to "clearly document how generative AI was used" in the README/index.md.

**Reading of the scoring:** Gen AI is tied for the largest criterion, and it also shows up in the README requirements and the video requirements, so it effectively touches ~50 of 100 points (Gen AI 20, docs 15, video 15). Naming MathWorks' own agentic toolkits in the list is a strong hint that using them is welcome.

**Prizes:** Global 1st $2,000, 2nd $1,500, regional (AMER/EMEA/APAC) $500 each. Eligible entries get a completion certificate and a LinkedIn recommendation.

**IP:** we keep ownership. MathWorks gets a licence to describe and promote the submission. We warrant the work is original and doesn't infringe third-party rights, so **CAD licence matters** (open-source model with a compatible licence, credited).

## 4. Our environment (checked 5 Dec 2026)

- MATLAB R2026a Update 4 on Mauro's Windows 11 machine, effectively all toolboxes, including Simscape, Simscape Multibody, Robotics System Toolbox, Navigation, Lidar, Computer Vision, Sensor Fusion, Reinforcement Learning, MPC, Simulink Control Design, Simulink Test, Simulink Check, Simulink Design Optimization, Report Generator, Simulink 3D Animation, ROS.
- MATLAB MCP Server Toolbox 0.4.0 is connected to Claude (run code, run files, run tests, check code, detect toolboxes).
- Agentic toolkits folder exists at `%USERPROFILE%\.matlab\agentic-toolkits` with `matlab` and `simulink` subfolders. Since G0 (10 Dec 2026) `setupProject` runs `satk_initialize`, which gives Claude Code the Simulink toolkit's model tools (`model_overview`, `model_read`, `model_edit`, `model_check`, `model_test`, `model_scan`, ...).
- For reinforcement learning: MuJoCo 4.2.0 and PyTorch 2.16.0 (processor version) in their own folder outside the project (30 Dec 2026).

## 5. Open-source CAD candidates (decided 2026-12-06: Unitree B2 + Z1, see `design/robot-model-options.md`)

- MathWorks "Quadruped Robot Locomotion Using DDPG Agent" example model (already Simscape)
- Unitree Go1/Go2 or A1 URDFs (unitree_ros), possibly with an arm (e.g. Unitree Z1 URDF); importable with `smimport`/`importrobot`
- Open Dynamic Robot Initiative Solo-12 (fully open-source hardware, CAD + URDF)
- ANYmal C URDF (ANYbotics, research licence to check)
- The two prior submissions above (check their licences)

## Sources
- Global Student Challenge page and Terms: https://www.mathworks.com/academia/students/competitions/student-challenge/global-student-challenge.html
- Project description: https://mathworks.github.io/MATLAB-Simulink-Challenge-Project-Hub/projects/Quadruped%20Robot%20with%20a%20Manipulator/
- Prior submissions: https://mathworks.github.io/MATLAB-Simulink-Challenge-Project-Hub/projects/Quadruped%20Robot%20with%20a%20Manipulator/submissions.md
- MATLAB Agentic Toolkit: https://www.mathworks.com/products/matlab-agentic-toolkit.html , https://github.com/matlab/matlab-agentic-toolkit
- Simulink Agentic Toolkit: https://www.mathworks.com/products/simulink-agentic-toolkit.html , https://github.com/matlab/simulink-agentic-toolkit
