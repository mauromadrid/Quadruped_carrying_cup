# Controller W against the learned legs on the stairs

31 December 2026. Our main controller (W: planned footholds, model predictive control, force optimisation) and the legs trained with reinforcement learning (L), on the same stairs with the cup: climbing, and walking down backward. Three seeds each way (0, 1, 2) in Simscape, on estimated state, from 10 flights (the two full missions give both directions for seed 0). Nobody fell and no water was spilled.

Every number covers the same stretch: the body from 0.65 m to 2.75 m, which is the six steps. Made with `compareLegs` (figures, tables) and `compareVideo` (side by side). All values per run: [climb](controller-comparison-up.csv), [way down](controller-comparison-down.csv).

Side by side, seed 0, started together, with the foot forces and joint torques: [climb](../media/compare/up_seed0.mp4), [way down](../media/compare/down_seed0.mp4).

## In short

- **L is much faster than the crawl W uses with the cup**: 5.3 s instead of 16 s up, 5.2 s instead of 26 s down, with about as many steps.
- **That comes from the gait, not from better control.** With its own trot, W climbs the same stairs with the cup in 4.6 s and keeps every stair requirement ([below](#the-same-climb-at-the-same-pace)). At that pace L is better in two things: calmer water and about 20 % less torque squared.
- **W keeps its limits and has reserve. L does not know most of them**, and it breaks two of our requirements: on the climb the calf joints turn up to 15 % faster than their rated speed, and in both directions some feet land too close to the edge of a step (closest: 0.1 cm up, 1.6 cm down, measured from the centre of the foot).
- **L's climb is lopsided**: the rear right foot carries 47 % of the weight, the rear left one 17 %. W loads all four equally. L's way down is even.
- **The split of the torque over the joints is nearly the same** for both. The calf carries about half of it or more (47 to 69 %).
- **L heats the motors less per crossing** (sum of torque squared: 55 % less up, 79 % less down), because it is on the stairs for a shorter time. On the climb its torque at any moment is even about 20 % higher (root mean square).

## Numbers

Mean of three seeds; "worst" is the worst of the three.

| | Limit | W up | L up | W down | L down |
|---|---|---|---|---|---|
| Time for the stairs (s) | | 16.1 | 5.3 | 25.8 | 5.2 |
| Steps | | 28 | 29 | 31 | 30 |
| Feet on the ground, mean | | 3.5 | 2.4 | 3.5 | 2.7 |
| Time with fewer than 3 feet | W: never | 0 % | 51 % | 0 % | 43 % |
| Closest foot to the edge of a step, worst (cm) | at least 4 | 10.4 | **0.1** | 9.1 | **1.6** |
| Closest foot to the next riser, worst (cm) | at least 2 | 6.1 | **0.2** | 7.3 | 6.3 |
| Force of one foot, 99th percentile (N) | W: 900 planned, 1200 | 430 | 694 | 478 | 501 |
| Time at the friction limit (foot about to slide) | | 0.9 % | 5.0 % | 0.2 % | 12.0 % |
| Largest hip torque, worst | 100 %, W: 90 % | 28 % | 36 % | 27 % | 28 % |
| Largest thigh torque, worst | 100 %, W: 90 % | 68 % | 85 % | 90 % | 56 % |
| Largest calf torque, worst | 100 %, W: 90 % | 66 % | 68 % | 65 % | 45 % |
| Largest joint speed, worst | 100 % of rated | 87 % | **115 %** | 55 % | 65 % |
| Torque squared, summed (1000 N²m²s) | | 319 | 142 | 523 | 110 |

Bold: misses the requirement (STR-04 footholds, STR-07 joint speed).

## Gait shape

![Gait, climbing](../media/compare/up_gait.png)
![Gait, way down](../media/compare/down_gait.png)

W moves one foot at a time and shifts the body over the other three first; that is the stop and go of its body path. L keeps two or three feet down and the body moves on without stopping. On the climb L swings the front feet high, 13 to 17 cm (median) above the start or landing height, W 9 cm.

## Force of a foot during contact

![Force, climbing](../media/compare/up_force.png)
![Force, way down](../media/compare/down_force.png)

On the climb W touches down softly (spike of about 350 N, median), holds the new foot at a few tens of newtons and then loads it. L steps on it at once: a spike of about 1300 N (median) for 2 to 4 ms, at most 4600 N. The height of such short spikes depends on the stiffness of the simulated ground, so compare the two controllers, not the value with a real robot. On the way down the two land alike (about 700 N and 800 N). The limits of W hold for the forces it asks for, not for these spikes: its largest one was 1550 N.

L uses up the friction mostly at the start and the end of a contact, when a foot carries little.

## Torque of the three joints

![Torque split, climbing](../media/compare/up_split.png)
![Torque split, way down](../media/compare/down_split.png)
![Torque over the contact, climbing](../media/compare/up_torque.png)
![Torque over the contact, way down](../media/compare/down_torque.png)

The one clear difference in the split is in the rear legs on the climb: L puts 69 % on the calf and 7 % on the hip, W 60 % and 14 %. On the way down it is W that reaches its own 90 % limit, at the thigh.

## Motor limits

![Torque and speed, climbing](../media/compare/up_motor.png)
![Torque and speed, way down](../media/compare/down_motor.png)

On the climb L's calf joints pass the rated speed of 14 rad/s in the swing and touch the line where the motor has no more torque to give. The training only limited the torque, not the speed, so the network could not learn to avoid it.

## Which limits each controller knows

| Limit | W | L |
|---|---|---|
| Torque | 90 % of the motor's, in the optimisation | motor limit in the training; torque costs reward |
| Joint speed | not in its optimisation, stays below | not in the training |
| Friction | counts on 0.4 (ground here: 0.60 to 0.62) | none; slipping costs reward |
| Force per foot | 900 N in the plan, 1200 N in the optimisation | none |
| Distance to the step edges | chosen by the planner | none; sees the step heights around it |

## The same climb at the same pace

Added on 1 January 2027. The comparison above sets a slow crawl against a fast gait. To separate the gait from the control, W climbed the same stairs with the cup on seeds 0 to 2 in three more gaits:

- **Own trot:** the trot W already uses on stairs without the cup. Cycle 0.6 s, each foot down 58 % of the time, diagonal legs together.
- **L's pace:** the same trot with the cycle time (0.74 s) and mean ground contact (61 %) measured on L.
- **L's gait:** also L's foot order, and the contact time of each foot. The rear left foot is then down only 30 % of the time.

| | L | W, crawl | W, own trot | W, L's pace | W, L's gait |
|---|---|---|---|---|---|
| Arrived without a fall or spill | 3 of 3 | 3 of 3 | 3 of 3 | 3 of 3 | **0 of 3**, all fell |
| Time for the stairs, mean (s) | 5.3 | 16.1 | 4.6 | 5.8 | |
| Spill margin, lowest and highest | 0.78 to 0.83 | 0.77 to 0.83 | 0.60 to 0.63 | 0.07 to 0.58 | |
| Closest foot to the edge of a step, worst (cm, at least 4) | **0.1** | 10.4 | 4.9 | 8.4 | |
| Largest joint speed of the whole flight, worst (rated: 100 %) | **117 %** | 86 % | 88 % | **165 %** | |
| Largest torque on the stairs, worst | 85 % | 68 % | 90 % | 91 % | |
| Torque squared, summed, mean (1000 N²m²s) | 142 | 319 | 180 | 218 | |

- **W keeps up.** Its own trot is slightly faster than L and meets every stair requirement.
- **L's pace does not suit W.** It still climbs, but joints turn too fast and on seed 1 the water came close to the rim.
- **W cannot walk L's gait.** With one rear foot down so little, it tips over sideways before or on the first steps. L learned to balance in it.
- **Where L is better at equal speed:** the water stays calmer (spill margin about 0.8 against 0.6), and the motors heat less.

This covers the climb only, on three seeds. W has not been tried at a trot down the stairs with the cup. The spill margins and joint speeds of L and the crawl are from the climbs of the final missions on the same seeds.

## What this does not show

- Three seeds are few, and their friction is nearly the same (0.60 to 0.62). A slippery stair may change the picture, above all for L.
- In the tables and figures before "The same climb at the same pace", the two walk at different speeds. Much of that difference comes from the gait, not from the method.
- Seed 0 comes from the full mission, seeds 1 and 2 from flights that start in front of the stairs or on top.

## Next for the learned legs

Train the climb again with the speed limit of the motors in the simulation, a cost for landing near an edge, and a cost for uneven load between left and right.
