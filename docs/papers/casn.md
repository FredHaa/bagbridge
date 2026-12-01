# Context-aware Social Robot Navigation (CASN)

F. Haarslev\*, W. K. Juel\*, A. Kollakidou, N. Krüger, L. Bodenhagen (\* equal contribution).
*ICINCO 2021*, pp. 426–433. [DOI 10.5220/0010554204260433](https://doi.org/10.5220/0010554204260433) ·
[PDF](https://pdfs.semanticscholar.org/cd60/7e16c700916c5b821cb6f8eab81030123437.pdf)

**In one sentence:** put costs around the people a robot sees, shaped by social-space theory *and*
by the situation (is the person standing, part of a group, walking towards the robot, crossing its
path?), so the standard ROS planner keeps a socially acceptable distance on its own.

<p align="center"><img src="../media/proxemics_straight.gif" width="100%" alt="Side by side, top-down: CASN (left) and SNL (right) as a person walks straight at the robot. CASN's robot swings wide around a cost placed between them; SNL's robot passes close."></p>
<p align="center"><sub>Direct collision, rendered from the experiment recordings by <code>bag_render</code>: CASN left, SNL right.
Tracked person with velocity, people-aware costmap, planned path and robot trail.</sub></p>

## The problem

A standard navigation stack treats people like any obstacle: inflate it, plan the cheapest path
around its *current* position. That path can be collision-free and still rude: too close, straight
through two people talking, or racing a person to the point where both paths cross. What is
acceptable depends on the context: where the robot is, what it is doing, and what the people
around it are doing.

## Social spaces

<p align="center"><img src="img/casn_spaces.svg" width="100%" alt="(a) Concentric intimate (0.45 m), personal (1.2 m) and social spaces around a person. (b) Three people facing a shared o-space, surrounded by the p-space."></p>

Hall (1966) describes zones around a person: **intimate** (reserved for people you know) and
**personal** (friends and family) inside arm's reach, then **social**. Kendon (1990) describes
groups: people in conversation stand in an *F-formation* around a shared **o-space** that outsiders
should not cross, inside the **p-space** the group occupies.

## Context in the cost function

The context **E** combines static parts that don't change during operation (the type of building
`E_B`, the robot's mission `E_M`, its size and appearance `E_R`) and dynamic parts observed per
person (their state `E_r(h)`, such as standing or walking, and the local crowd density `E_d(h)`):

$$E_S = \{E_B, E_M, E_R, \dots\},\qquad E_D = \{E_r, E_d, \dots\},\qquad E = \{E_D, E_S\}$$

The cost of a point **x** sums a person's intimate and personal spaces, and the cost of a group sums
its o- and p-spaces. The total cost of a point **p** adds up every person **h** and group **g**:

$$C_p(x,h\mid E) = \sum_{j\in\{i,p\}} k_{h,j}(x,h\mid E),\qquad
C_g(x,g\mid E) = \sum_{i\in\{o,p\}} k_{g,i}(x,g\mid E)$$

$$C_{tot}(p\mid E) = \sum_h C_p(p,h\mid E) + \sum_g C_g(p,g\mid E)$$

The context decides *which* `k` is used. For a person who stands still (velocity ≈ 0 m/s), it is
a constant cost inside each space; groups work the same way with the o- and p-space radii:

$$k_{h,j}(x,h)=\begin{cases}c_j & \text{if } |x-h|<r_j\\ 0 & \text{otherwise}\end{cases}$$

The baseline, the ROS package `social_navigation_layers` (SNL), uses a Gaussian with an amplitude,
variance and cutoff instead. For the comparison, its parameters were set so that the gradient's
radius matches CASN's model and the costs at the personal and intimate radii agree:

<p align="center"><img src="img/casn_cost.svg" width="90%" alt="Cost against distance: CASN is a two-level step down at 0.45 m and to zero at 1.2 m; SNL is a Gaussian falling to its cutoff at 1.2 m."></p>

## Four situations, four cost models

<p align="center"><img src="img/casn_scenarios.svg" width="100%" alt="Four panels: around a static person; around a group's o-space, where SNL drives through; a cost on the collision point between robot and an approaching person; for a crossing person, a cost ahead and away from the person so the robot passes behind."></p>

1. **Static person.** Costs on the intimate and personal space (above).
2. **Static group.** People are clustered into groups by position and orientation: at most 3 m
   apart, and rewarded for facing each other or a shared focus point (where their lines of sight
   intersect). The o-space and p-space get costs, so the planner goes around the whole group. SNL
   has no notion of groups and plans straight through the gap between the two people.
3. **Person walking at the robot.** Instead of the person's current position, the cost goes on the
   predicted **collision point** `ĥ = h − p·v`, where `v` is the vector from the robot `r` to the
   person `h`. `p` is set from the person's speed, so the robot reacts earlier to a fast walker.
   Once `|ĥ − r| < d = 2 m`, `ĥ` is frozen so the robot commits to its avoidance instead of
   oscillating. SNL stretches its Gaussian along the person's direction of motion instead.
4. **Person crossing the robot's path.** `ĥ` goes ahead of the robot at `p·v_x` (`p = 0.8`) and is
   shifted along `−v_y`, so the robot passes **behind** the person, where they came from. SNL's
   cheapest path leads *in front* of the person, so the robot has to brake to avoid them.

## Experiments

A robot with an Intel RealSense D455 drove back and forth between two points. Three test subjects
stood in its way (scenarios 1 and 2) or walked across or into its path at a speed they found
natural (3 and 4). The trials were blinded and randomised: the subjects did not know which method
was running. People were detected and tracked with the [tracking framework](tracking-framework.md).
To feed SNL the same detections, a bridge translated them into the leg-detector messages SNL was
built for. Ground truth came from AR markers on the subjects and the robot, seen by an overhead
camera.

The measures were the closest the robot came to a person in each trial (averaged: **d**), and how
many trials entered the personal space (1.2 m):

<p align="center"><img src="img/casn_results.svg" width="100%" alt="Grouped bars: mean closest approach CASN vs SNL: static person 1.29 vs 1.25 m, static group 1.39 vs 0.76, direct collision 1.11 vs 0.84, orthogonal 1.70 vs 0.99; intrusions 4/30 vs 14/30, 0/10 vs 10/10, 16/29 vs 33/33, 0/15 vs 12/15."></p>

| Scenario | CASN: n | CASN: d | CASN: intrusions | SNL: n | SNL: d | SNL: intrusions |
|---|---|---|---|---|---|---|
| Static person | 30 | 1.29 m | 4 | 30 | 1.25 m | 14 |
| Static group | 10 | 1.39 m | 0 | 10 | 0.76 m | 10 |
| Direct collision | 29 | 1.11 m | 16 | 33 | 0.84 m | 33 (1 intimate) |
| Orthogonal collision | 15 | 1.70 m | 0 | 15 | 0.99 m | 12 |

CASN never entered the personal space in the group and crossing scenarios. The paper's per-speed
rows also show CASN at a similar distance at every walking speed (crossing: 1.69–1.72 m; SNL
0.73–1.21 m), but see the note on those speed groups below. The one intimate-space intrusion in
the table was SNL's, and it was a collision.

### The other scenarios in the recordings

| Static group: CASN goes around, SNL through the middle | Crossing (`diagonal` in the data): CASN passes behind |
|---|---|
| <img src="../media/proxemics_group.gif" alt="Static group, CASN left and SNL right"> | <img src="../media/proxemics_diagonal.gif" alt="Orthogonal crossing, CASN left and SNL right"> |

<p align="center"><img src="../media/proxemics_static.gif" width="50%" alt="Static person, CASN left and SNL right"><br><sub>Static person.</sub></p>

## Reproduced from the raw recordings

The analysis script (`calc_dist.py`) is ported to C++ as `proxemics_eval` in
[`bagbridge_eval`](../../src/bagbridge_eval). Run on the original ROS1 bags, it reproduces every
number the original script prints. Against the published "all trials" rows:

| Scenario | Paper: CASN | `proxemics_eval`: CASN | Paper: SNL | `proxemics_eval`: SNL |
|---|---|---|---|---|
| Static person | 1.29 m, 4 | 1.30 m, 4/30 | 1.25 m, 14 | 1.25 m, 14/30 |
| Static group | 1.39 m, 0 | 1.39 m, 0/10 | 0.76 m, 10 | 0.76 m, 10/10 |
| Direct collision | 1.11 m, 16 | 1.11 m, 16/29 | 0.84 m, 33 | 0.84 m, 33/33 |
| Orthogonal collision | 1.70 m, 0 | 1.70 m, 0/15 | 0.99 m, 12 | 0.99 m, 12/15 |

The static-person mean is 1.30 m from the script against 1.29 m in the paper; everything else
matches. Porting also showed that the script's slow/medium/fast groups behind the per-speed rows of
Tables 2 and 3 were not grouped by the person's speed. The "all trials" rows above don't depend
on that. Details in [docs/evaluation.md](../evaluation.md).

```bash
proxemics_eval /data/experiments/collision_detection/straight \
  --calibration /data/experiments/collision_detection/calibration_dynamic_groups.bag --plot straight.svg
```

---
Figures are redrawn from the paper's descriptions and tables (`python3 docs/papers/make_figures.py`);
the animations are rendered from the experiment recordings, with camera images left out.
