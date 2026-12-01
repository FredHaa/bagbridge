# An Integrated Object Detection and Tracking Framework for Mobile Robots

W. K. Juel\*, F. Haarslev\*, N. Krüger, L. Bodenhagen (\* equal contribution).
*ICINCO 2020*, pp. 513–520. [DOI 10.5220/0009888405130520](https://doi.org/10.5220/0009888405130520) ·
[PDF](https://pdfs.semanticscholar.org/e2a0/113f7630f550c11ea1018b6d343e5a12f5b9.pdf)

**In one sentence:** detect people and objects in the robot's RGB-D cameras, turn every detection
into a 3D position *in the map*, and track those positions with one global tracker, so tracking
survives the robot moving, turning and handing people over between cameras.

<p align="center"><img src="../media/tracking.gif" width="70%" alt="Top-down render of a recording: tracked people with IDs and velocity vectors around the robot"></p>
<p align="center"><sub>The tracker's output in a real recording, rendered from the converted bag by <code>bag_render</code>.</sub></p>

## The problem

Multi-object trackers are usually built and benchmarked in the image plane (e.g. the MOT
challenge). On a mobile robot that breaks in two ways:

<p align="center"><img src="img/tracking_mapframe.svg" width="100%" alt="Left: a standing person's bounding box jumps when the robot turns, and pixel coordinates of two cameras cannot be compared. Right: in the map, the person keeps one position while the robot moves."></p>

The fix is to change the tracker's state space from pixels to the 3D position in the map frame.
The robot's localisation already knows where each camera is, so the conversion costs almost
nothing. A person standing still then stays still in the tracker, whatever the robot does.

## The framework

<p align="center"><img src="img/tracking_pipeline.svg" width="100%" alt="Pipeline: M RGB-D drivers feed a camera gate, which routes images to N detectors; a map frame transformer, using the localiser, puts detections in the map; one global tracker follows them."></p>

- **Camera gate.** Any number of RGB-D cameras, any number of detectors. A ROS service connects a
  camera to a detector (and sends the camera intrinsics), so a detector only gets the cameras it
  needs, e.g. obstacles only from the camera facing the driving direction.
- **Detectors** use CenterNet. When several cameras feed one detector, their images are processed
  as one batch to save GPU time.
- **Map frame transformer.** Detections from all cameras are moved into the map frame with the
  localisation (ROS navigation stack). Transforming to the robot's base frame instead would make
  static objects appear to move whenever the robot does.
- **Global tracker.** DeepSORT, with the Kalman filter's state changed to the 3D map position (plus
  pose if available). Appearance features come from a siamese CNN applied to the object's image
  crop.

### From pixels to a map position

<p align="center"><img src="img/tracking_detection.svg" width="100%" alt="Five steps: CenterNet detection, median depth in a centre square, back-projection with intrinsics, transformation to the map, DeepSORT tracking; plus how the median depth and the torso direction are taken."></p>

The median depth in a small square at the box centre ignores the background pixels that a
bounding box always contains. The human-pose variant also gives keypoints. Projected to 3D, the
shoulders give the direction the torso faces: the normal of the shoulder line.

## Experiments

The robot carried two Intel RealSense cameras (front and back) 82 cm above the floor. Ground truth
came from AR markers worn by the test subjects and mounted on the robot, seen by an overhead camera
in the hallway, plus a reference marker on the floor to calibrate that camera into the map. In 40
trials (6,118 frames) the robot was standing or driving, with one or two people walking through
one or both cameras' fields of view. Metrics are CLEAR-MOT: **MOTA** (accuracy combining false
positives, misses and identity switches), **ID Sw** (identity switches) and **Frag**
(interrupted trajectories).

| Detector | MOTA | ID Sw | Frag |
|---|---|---|---|
| BBox-ResNet-18 | 0.740 | 9 | 5 |
| BBox-DLA-34 | 0.725 | 10 | 7 |
| Pose-DLA-34 | 0.742 | 19 | 6 |

Few identity switches over 6,118 frames means identities survive occlusions, the robot's blind
spots and the handover between front and back camera. When a person leaves the view entirely, the
Kalman filter keeps predicting with a constant velocity, so the trajectory continues without a
fragment.

Everything runs on the robot's Jetson AGX Xavier:

<p align="center"><img src="img/tracking_runtime.svg" width="90%" alt="Line chart: tracking rate falls with the number of cameras, from 13.3 to 5.9 Hz for BBox-ResNet-18, 11.6 to 4.8 Hz for BBox-DLA-34 and 7.5 to 2.6 Hz for Pose-DLA-34."></p>

| Detector | 1 camera | 2 | 3 | 4 |
|---|---|---|---|---|
| BBox-ResNet-18 | 13.3 Hz | 11.5 Hz | 7.9 Hz | 5.9 Hz |
| BBox-DLA-34 | 11.6 Hz | 9.2 Hz | 6.3 Hz | 4.8 Hz |
| Pose-DLA-34 | 7.5 Hz | 5.1 Hz | 3.3 Hz | 2.6 Hz |

The paper argues that even the slowest configuration, 2.6 Hz, is enough in the slow-paced settings
(e.g. a hospital ward, where it was also tested qualitatively) that such robots work in.

## Reproduced from the raw recordings

The evaluation script behind Table 1 (`calc_mot.py`) is ported to C++ in
[`bagbridge_eval`](../../src/bagbridge_eval). It runs directly on the original ROS1 bags and
reproduces the table exactly:

| Detector | MOTA (paper → `mot_eval --legacy`) | ID Sw | Frag |
|---|---|---|---|
| BBox-ResNet-18 | 0.740 → 0.7404 | 9 → 9 | 5 → 5 |
| BBox-DLA-34 | 0.725 → 0.7251 | 10 → 10 | 7 → 7 |
| Pose-DLA-34 | 0.742 → 0.7422 | 19 → 19 | 6 → 6 |

Reproducing it also showed what the numbers depend on. The script matches ground truth and tracks
without a distance limit, so a person and a track at opposite ends of the hallway still count as a
match (overall MOTP is 0.82–0.85 m). With a 1 m matching gate the ranking stays, but the absolute
accuracy is about half:

<p align="center"><img src="img/tracking_mota.svg" width="90%" alt="Bar chart: MOTA as published 0.740, 0.725, 0.742; with a 1 m gate 0.346, 0.342, 0.397."></p>

The details, including how the order of messages with equal timestamps changes the results, are in
[docs/evaluation.md](../evaluation.md).

```bash
mot_eval /data/experiments/icinco_tracking/tracked_people/ctdet_dla --legacy          # Table 1
mot_eval /data/experiments/icinco_tracking/tracked_people/ctdet_dla --max-distance 1.0 # gated
```

---
Figures are redrawn from the paper's descriptions (`python3 docs/papers/make_figures.py`); the
animation is rendered from the actual recordings. This paper's tracker produced the people tracks
that the [CASN paper](casn.md) navigates around.
