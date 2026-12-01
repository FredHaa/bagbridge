# Evaluation scripts, ported to C++ / ROS 2

My PhD experiments were evaluated with three Python scripts written against ROS1 (`rosbag`,
`rospy`, `tf`) in 2020–2021. [`bagbridge_eval`](../src/bagbridge_eval) ports them to C++20 and ROS 2.
They now read the original ROS1 bags directly (through bagbridge) or converted rosbag2.

| Original | Port | What it computes |
|---|---|---|
| `calc_mot.py` (ICINCO tracking) | `mot_eval`, and the `mot_evaluator` node | CLEAR-MOT metrics of the people tracker against AR-marker ground truth |
| `calibrate_marker_plane.py` | `marker_calibration` (prints the transform, or `--publish` broadcasts it on `/tf_static`) | Pose of the floor reference marker, averaged over a calibration recording |
| `calc_dist.py` (collision avoidance) | `proxemics_eval` | Robot–person distances, personal/intimate-zone violations per navigation method, plots |

The originals are kept unmodified in
[`scripts/validation/original`](../src/bagbridge_eval/scripts/validation/original).

## How the port was validated

`motmetrics` and the ROS1 tools are not reimplemented from their documentation. They are compared
against the real thing in two ways:

1. **Unit tests against motmetrics itself.** `scripts/gen_mot_cases.py` runs py-motmetrics 1.2.0
   (the version of the time) on 31 sequences: 1,298 frames with missing pairs, empty frames,
   486 identity switches and objects that come and go. The test suite requires the C++ accumulator
   to produce the same events, in the same order, and the same metrics. This runs in CI.
2. **The original scripts on the real recordings.** [`validate.sh`](../src/bagbridge_eval/scripts/validation/validate.sh)
   runs the three original scripts unmodified in a Python 3.8 container with the library versions
   of the time. Small stand-ins for the ROS1 APIs they import let them run without ROS1. It then
   runs the ports with `--legacy` on the same data and compares every number printed:

   ```
   tracking: 118 rows, 1062 values compared; differing rows: 0; largest MOTP/MOTA difference 5.0e-11 (reference printed with 10 decimals)
   proxemics: 187 numbers compared, 0 mismatches, largest relative difference 4.9e-15
   ```

   The 115 tracking trials of three detectors and all four collision scenarios match. The
   calibration matches to the last digit (up to the irrelevant sign of the quaternion).

Getting to zero differences surfaced three things worth knowing about the original evaluation.

## Findings

**1. Message order decides the tracking results.** The tracking bags were recorded while
replaying at 0.2× with `--clock`, so many messages share a timestamp. `calc_mot.py` pairs "the
latest ground truth with the latest tracker output", so the order of tied messages changes which
frames are compared. My first version of the reader broke ties in a different order than ROS1's
Python `rosbag`, and 77 of the 118 rows differed, mostly in MOTP. The reader now reproduces
`rosbag`'s order: by connection, then file position. The live `mot_evaluator` node is subject
to the same effect through the middleware: on trial `1_1` its counts match, and MOTP is
0.231 m instead of 0.228 m.

**2. `calc_mot.py` carried unpaired messages from one trial into the next.** The pairing state
was initialised once for all bags, so a message left over at the end of one trial was paired
with the first message of the next. This added a frame or a false positive in 6 of 115 trials. The
effect on the published numbers is negligible (overall MOTA +0.0002 to +0.0005), but the default
mode now evaluates each trial independently.

**3. No matching gate.** `calc_mot.py` passes raw distances to motmetrics, so a ground-truth
person and a track at the other end of the room still count as a correct match. The
overall MOTP of ~0.83–0.85 m is a symptom. With a 1 m gate (`--max-distance 1.0`):

| Detector | MOTA (original, no gate) | MOTA (1 m gate) | Misses | MOTP (1 m gate) |
|---|---|---|---|---|
| ctdet_dla | 0.725 | 0.342 | 201 → 956 | 0.41 m |
| ctdet_resnet | 0.740 | 0.346 | 213 → 996 | 0.40 m |
| multi_pose_dla | 0.742 | 0.397 | 172 → 840 | 0.42 m |

The ranking of the detectors does not change, but the absolute numbers do. The script in the
data folder may not be exactly the version behind the published table.

**4. `calc_dist.py`'s speed groups were not grouped by the person's speed.** The script builds
one speed entry per *marker* per trial, including the robot's, then pairs that list with the
trials by position. In the static scenario, where people stand still, the "slow/medium/fast"
groups came out at 0.01/0.24/0.53 m/s. By default the port uses each person's own speed (≈0.01 m/s
in the static and group scenarios, 0.7–1.4 m/s when walking). The rows over all trials do not
depend on this and are identical in both modes:

| Scenario | CASN: mean closest approach | CASN: trials < 1.2 m | SNL: mean closest approach | SNL: trials < 1.2 m |
|---|---|---|---|---|
| static | 1.30 m | 4 / 30 | 1.25 m | 14 / 30 |
| straight | 1.09 m | 16 / 29 | 0.81 m | 33 / 33 |
| diagonal | 1.70 m | 0 / 15 | 0.99 m | 12 / 15 |
| group | 1.39 m | 0 / 10 | 0.76 m | 10 / 10 |

<p align="center"><img src="media/proxemics_group.svg" width="85%" alt="Distance between robot and the two people over time in the group scenario, CASN versus SNL"></p>

Each scenario needs a calibration recording, and the bags don't say which belongs to which. The
validation uses `calibration_static.bag` for the static and straight scenarios and
`calibration_dynamic_groups.bag` for diagonal and group.

## Usage

```bash
# Tracking metrics per trial and overall; --legacy reproduces calc_mot.py exactly
mot_eval /data/icinco_tracking/tracked_people/ctdet_dla --max-distance 1.0 --csv dla.csv

# Same, live: play a ROS1 bag and evaluate it, composed in one process
ros2 launch bagbridge_eval evaluate_tracking.launch.py bag:=/data/.../ctdet_dla/1_1.bag rate:=2.0
ros2 topic echo /mot_evaluator/metrics

# Floor reference from a calibration recording, printed or served on /tf_static
marker_calibration /data/collision_detection/calibration_static.bag [--publish]

# Proxemics per scenario, with the original figure as SVG
proxemics_eval /data/collision_detection/group --calibration /data/collision_detection/calibration_dynamic_groups.bag \
    --scenario group --plot group.svg --csv group.csv
```

## Design

- `MotAccumulator` follows motmetrics' algorithm step by step: continue earlier matches, solve the
  rest as a minimum-cost assignment, count switches, misses and false positives. It reproduces
  motmetrics' handling of forbidden pairs and empty frames, and how the OVERALL row aggregates.
- `solve_assignment` is the shortest augmenting path algorithm SciPy uses (Crouse 2016), including
  its tie-breaking. It is tested against exhaustive search on 2,000 random rectangular problems.
- The calibration averages orientations with Markley's eigenvector method (Eigen), which, unlike
  averaging components, is unaffected by the sign ambiguity of quaternions.
- Data access is separate from the metrics. `TrackingEvaluator` takes messages, so the bag tool
  and the live node share it.
- `--legacy` exists only to prove the port. Everything it reproduces that I consider a bug is
  documented at the code that implements it.
