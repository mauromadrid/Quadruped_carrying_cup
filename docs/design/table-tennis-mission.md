# Table tennis in the full mission (proposal, 2026-12-28)

Status: proposed, waiting for Mauro's choice of place. Nothing of this is built yet.

## Where the game goes

| | A. After the descent, on the floor (recommended) | B. On the top landing (MIS-01 as written) |
|---|---|---|
| Room | Floor slab of 20 x 20 m | Landing 1.5 m deep and 1.2 m wide; the table is 2.74 x 1.525 m |
| Cup | Goes back to the pedestal it came from, at a height the arm is known to reach | Needs a second pedestal on the landing |
| Paddle | On a stand beside the pedestal | Carried up, or a stand on the landing |
| After the game | Mission ends | Swap the paddle for the cup again, then descend |
| Risk | A failed game cannot spoil the stairs or the cup | A fall during the game costs the descent |
| Cost | MIS-01 order changes: scan, pick cup, climb, descend, place cup, play | The landing in the plant and the stair map must grow to about 5 m |

## Sequence for A

`DESCEND -> APPROACH_PEDESTAL -> PLACE -> PICK_PADDLE -> WALK (turn to the table) -> TABLE_TENNIS -> DONE`

1. PLACE: the grasp path in reverse (`graspPlan`): above the pedestal, down, open, back. Done when the arm torques no longer show the cup and the gripper is open.
2. PICK_PADDLE: `graspPlan` with the paddle's grip point. The stand's position is part of the nominal course, as the pedestal area is now.
3. WALK: turn about 180 degrees and trot to the playing position. The stairs are ahead of the robot, so the table stands behind it.
4. TABLE_TENNIS: 10 balls, then DONE. A missed ball does not fail the mission.

## What has to change

| Part | Change |
|---|---|
| Plant | Cup can be released (now the weld is for good); paddle on a stand, welded when grasped; tool mass switches cup, none, paddle during a run; table with a yaw angle, together with the stairs scene; launcher starts on a mission time or signal, not at a fixed time |
| Planner, ball filter | Work in the table's frame: now both assume the table lies along world x and starts at a fixed place |
| Table position | Probably no new sensing. At the end of six saved 95 s missions (EKF, seeds 2, 3, 8, 13, 14, 20) the estimate was 10 to 15 mm off in x, up to 15 mm in y, 15 to 22 mm in z, and up to 1.6 deg in heading. Offline (ideal arm, standing robot, 16 balls per case) nothing was lost with these errors, nor with 3 deg or 4 cm of height alone; 3 deg moves the landing point 16 to 17 cm sideways. The turn and the walk to the table add error, still to be measured |
| Mission chart | The states above; new `ObjectId`/mode use only, no new bus fields expected |
| Tests | Place and re-grasp alone, game from a turned start, then full missions on random seeds |

## Order of work

1. Table frame in planner and filter, tested offline with a turned table (no plant change).
2. PLACE, then PICK_PADDLE, each flown alone from the pose where the descent ends.
3. Fly the game in the full model with these pose errors put in on purpose, to confirm the offline result.
4. The whole chain on seeds 0 to 24.

Main risks: the changes in the plant (release of the cup, tool change during a run) are the largest part of the work. Fallback: show the game as its own task beside the mission.
