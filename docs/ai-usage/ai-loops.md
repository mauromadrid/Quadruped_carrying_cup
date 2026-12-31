# Problems the AI found, fixed and measured

Each row is one loop: Claude Code found a problem in the simulation results, changed the design, and measured the same thing again. The [README](../../README.md#how-generative-ai-was-used) shows the four most telling ones.

| Problem | What the AI did | Before | After |
|---|---|---|---|
| Descents passed every check, but a 3-D replay showed a shin inside a step | Wrote a [shin contact metric](../../+metrics/shinContact.m), withdrew the earlier results, turned the robot around for the descent and moved the footholds | 21 of 21 descents and 13 of 21 climbs touched | 0 of 42 |
| The cup jerked at foot impacts | Traced the peaks to a late feedforward and stepped references, and tested fixes on recorded motion before simulating them | Largest angle 83 to 101 deg | 22 to 37 deg after this pass |
| The trot descent rarely met the requirements | Compared eight saved flights and found that one foot left the top landing a step early | 3 of 8 pass | 40 of 40 pass |
| The MPC was slow | Used the structure of the problem, wrote a solver that works foot by foot and turned on compiler optimisation | 8.0 ms | 0.47 ms |
| Knees of standing legs reached their limit under pushes | Found that the position controller overrode the MPC, and taught both to respect the leg's length | 8 of 8 flights | 0 of 8 |
| One pushed climb kept falling | Repeated it from slightly shifted starts and found feet landing past the side edge of the stairs | 3 of 8 fall | 0 of 8 fall |
| Returned balls landed far from the aim point | Recomputed 24 returns with one input at a time set to its true value, found the spin estimate to blame, and replaced the spin network with a fit of the flight physics | 29 cm (median) | 13 cm |
| The arm's damping of the water hardly worked | Noticed that a second simulator, MuJoCo, showed calmer water than Simscape, and found two causes: jolts at the hand corrupted the cup's simulated accelerometer, and the estimate ignored a cup the robot had picked up itself | Water rose 9.6 mm in a mission (seed 0) | 4.7 mm |
| After the mission the robot misjudged its place at the table | Corrected it from the table's outline in the lidar | Ball predicted up to 93 mm off (seed 2) | 25 mm |

The first row is why every result here is tied to a metric: the simulation did not model contact between shins and stairs, so the numbers looked perfect until the agent drew the picture.

## The record

A hook logs each agent tool call on the development computer to [`action-log.jsonl`](../ai-usage/action-log.jsonl). [`AI_USAGE.md`](../ai-usage/AI_USAGE.md) maps every component to the work that built it. On 20 December it covered 3,635 actions and 217 of 217 components; it will be regenerated for the submission. The work was organised by the ten roles in the [agent roster](../design/agent-roster.md). One main session took these roles in turn; they were not separate agents running at once. Planning discussions in the Claude app are not in the log; their outcomes are in the [decision log](../reference/decisions.md).
