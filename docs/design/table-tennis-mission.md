# Table tennis in the full mission

Status 2026-12-30: built, flown and committed (`68e5d3f`). The place in the mission (after the descent) is still marked as a proposal in the decision log; Mauro can change it.

**Latest result (29 December, estimated state):** full missions with seeds 0 and 3, 10 of 10 balls each, no fall, no spill, predicted ball position at most 25 and 18 mm off. The committed version (spin from the physics fit) was flown with seed 3: 10 of 10, landing 13 cm (median) from the aim point, 22 mm. The results table below is from 28 December, **before** the robot corrected its place at the table with the lidar; that correction solved the FUN-05 problem described under it (`table-tennis-spin.md`, "Place at the table from the lidar").

## Sequence

`... CLIMB -> STAND (top) -> DESCEND -> APPROACH_PEDESTAL -> PLACE -> PICK_PADDLE -> WALK -> TABLE_TENNIS -> DONE`

| State | What happens | Ends when |
|---|---|---|
| APPROACH_PEDESTAL | Back to x = -0.12 m with the cup. Closer (0.16 m, where the descent ends) arm joint 4 met its stop 7 cm above the spot and the cup was dropped | Within 4 cm, all feet down, 2 s |
| PLACE | `placePlan`: over the spot of the pick-up, down, let go, back. Its height is kept relative to the feet, because the estimated height drifts 15 to 22 mm in a mission. The arm stays in CARRY_CUP until the cup stands (with GRASP the body's last step spilled it) and never opens more than 15 mm from the spot | Gripper open, 12 s |
| PICK_PADDLE | `graspPlan` to the paddle's stand at (0.25, -0.75), handle 0.80 m high. The wrist camera finds blade and handle near that place (`paddleFind`), the arm torques tell whether the paddle is in the hand (`heldCup`), up to three tries | Paddle weighed in the hand, about 13 s. Without it after 50 s: DONE |
| WALK | Trot turn by 180 degrees to `params.table.frame` (-0.4, 0), back to the stairs | Within 5 cm and 0.05 rad |
| TABLE_TENNIS | Correct the place from the table's outline in the lidar (`tableFix`, 2 s), stand and return the balls (`returnPlan`) | No moving ball for 6 s (`ballMoving`: a ball lying at the net does not count) |

## Why after the descent and not on the top landing (MIS-01 as written)

| | After the descent | On the top landing |
|---|---|---|
| Room | Floor of 20 x 20 m | 1.5 m deep, 1.2 m wide; the table is 2.74 x 1.525 m |
| Cup | Back to the pedestal it came from | A second pedestal on the landing |
| Risk | A failed game cannot spoil the stairs or the cup | A fall during the game costs the descent |

## Changes outside the planner

- Plant: the hand can let go of the cup (it stands if let go at most 1 cm above and 5 degrees tilted, else it falls); the paddle latches on its stand (`plantPaddleObject`, 3 cm); table and launcher in a play frame (`playFrame`); the launcher's schedule starts when the robot has stood at the table with the paddle for 3 s (`launcherReady`). The robot gets no signal from the launcher.
- Mission reads whether a ball is in sight one step late: perception reads from Mission which tool is in the hand, and a direct connection was an algebraic loop.
- No bus or port change on 28 December. Since then: IFACE 1.3 to 1.5, see `interface-contracts.md`.

## Results of 28 December (controller W, estimated state)

| Run | Balls returned | Fall / spill | FUN-05, largest | Foot slip |
|---|---|---|---|---|
| Without the stairs, seed 0 | 5 of 5 | none | 32.5 mm | 3.0 mm |
| Full mission, seed 0 | 10 of 10 | none | 36.3 mm | 3.9 mm |
| Full mission, seed 3 | 10 of 10 | none | 32.6 mm | 4.7 mm |
| Full mission, seed 8 | 10 of 10 | none | 32.6 mm | 2.8 mm |
| Full mission, seed 13 | 10 of 10 | none | 38.8 mm | 3.2 mm |
| New cup pick-up, seed 0 | 10 of 10 | none | 40.9 mm | 4.4 mm |
| New cup pick-up, seed 3 | 10 of 10 | none | 45.7 mm | 5.5 mm |
| Table height from the feet, seed 3 | 10 of 10 | none | 46.8 mm | 5.5 mm |
| Table height from the feet, seed 5 | 10 of 10 | none | 44.6 mm | 7.6 mm |
| Table height from the feet, seed 1 | 10 of 10 | none | 49.9 mm | 4.2 mm |
| Table height from the feet, seed 2 | 10 of 10 | none | **78.8 mm** | 5.8 mm |

The mission takes 162 to 165 s. The predicted ball position 100 ms before the hit meets the Must (5 cm) except in seed 2, and never the Should (2 cm); in runs that start at the table it was at most 20 mm. The cause is the robot's own estimate. Its height is 25 to 40 mm too high at the table: about 15 mm from the stairs, about 12 mm from the trot turn to the table and up to 13 mm from the game. In seed 2 its heading was also 2.2 degrees off after the turn, which moves the ball 7 cm sideways. Relative to the robot the ball's estimate was at most 17 mm off in seeds 0, 3 and 5, which is why the hits work. FUN-05 is measured in the world, so it needed a correction of the estimate at the table; done on 29 December with the table's outline in the lidar.

The filter and the planner take the table's height from the ground under the feet (`tableHeight`), so the bounce fits the estimated height. This does not change FUN-05 (seed 3: 45.7 mm before, 46.8 mm after); one flight each is too little to tell whether the returns land better.

## Cup pick-up: gripper and pedestal

Measured with the gripper's mesh against the pedestal. From x = 0.1 m the pose before the grip was out of reach: arm joint 4 met its stop, the hand hung up to 0.4 m behind its path, then swept 10 cm too low and cut up to 45 mm into the pedestal (seeds 0, 3 and 8). Now the robot stops for the pick-up 12 cm further back (`missionParams` `P.approach`) and the hand comes from 10 cm above (`planningParams` `h_pre`). In seeds 0 and 3 the hand then stays within about 10 mm of its path.

## Limits

- No contact model for the arm and legs against pedestals, table, cup and paddle stand. In seeds 0 and 3, measured from the links' centre lines: paddle to cup 15 cm, legs to pedestal 11 cm. With the gripper's mesh: 9 to 14 mm to the paddle stand; 5 to 6 mm of overlap with the pedestal's top while it holds the cup there (the grip point is 3 cm above the top), so a real cup would need a higher grip. The mesh also overlaps the cup by about 35 mm when it lets go; the opening jaw was not looked at further.
- The table's position is known to the mission and not randomised. The stand's is known roughly (search radius 35 cm) and not randomised; the wrist camera measures it, with an exactly known camera mounting.
- The cup's 0.5 kg stay in the arm's feedforward while it lifts the paddle (0.15 kg); the joint control corrects it.
