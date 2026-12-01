# bagbridge

**Bring ROS1 recordings into ROS 2: convert, replay and visualise `.bag` files with modern C++20.**

<p align="center">
  <img src="docs/media/tracking.gif" width="49%" alt="Top-down render: tracked people with velocity vectors and a people-aware costmap around a mobile robot">
  <img src="docs/media/rviz.gif" width="49%" alt="RViz2 showing a ROS1 bag played live into ROS 2: map, RealSense point clouds and tracked people">
</p>

ROS1 reached end of life in 2025, but years of robot recordings still sit in ROS1 bags. I wrote
bagbridge to move my PhD recordings (1,039 bags, ~300 GB of people detection, tracking and
people-aware navigation experiments) into ROS 2. It converts them to rosbag2/MCAP, plays them
straight into a live ROS 2 graph, and renders them to video.

| | |
|---|---|
| `bagbridge convert` / `batch` | ROS1 bag → rosbag2 (MCAP or sqlite3), in parallel over whole directory trees, optionally compressing images and thinning point clouds on the way |
| `bagbridge msggen` | Generates buildable ROS 2 interface packages for custom message types, from the definitions recorded inside the bags, merging diverging versions |
| `bagbridge verify` | Proves the converted bytes are exactly what the ROS 2 middleware would produce |
| `ros1_bag_player` | Lifecycle component that plays a ROS1 bag into ROS 2 with `/clock`, no conversion step. Offers rosbag2's own control services: pause, seek, step, burst, rate |
| `bag_render` | Headless top-down renderer (maps, costmaps, point clouds, markers, tracked people, robot trail) → MP4/PNG |
| `view.launch.py` | RViz2 with a config generated from the topics the bag actually contains |
| `bagbridge_eval` | The thesis evaluation scripts ported to C++/ROS 2, validated against the originals ([details](docs/evaluation.md)) |

It uses no ROS1 code. The bag format, the `.msg` language and both wire formats are implemented
from their specifications.

## Results on real data

All numbers are from the recordings in my PhD dataset, run in the Docker image on a 24-core workstation.

- **All 1,039 bags parse, and every topic in them has a valid conversion plan**: 14 message types,
  including two custom packages that have no ROS 2 port.
- **Byte-exact output.** All 38,906 messages of the demo recordings deserialize with the ROS 2 C++
  type support, and re-serializing them reproduces our CDR **byte for byte**
  (`bagbridge verify`). This includes `PointCloud2`, `Marker` (which gained 4 fields in ROS 2)
  and three different versions of the custom `object_msgs/Objects`.
- **Fast.** 8.2 GB converted in 23 s (≈355 MB/s with 8 workers). Reading is zero-copy: a 14 GB bag
  streams in timestamp order in 44 s with negligible CPU, limited by the disk.
- `msggen` scans all 1,039 bags (connection records only) in 40 s.
- **4–9× smaller with transforms.** `-t jpeg -t png -t voxel=0.02` turns a 2.5 GB demo into
  584 MB (7.4 s), and a RealSense recording with raw colour, depth and point clouds from 160 MB into 17 MB.
  Depth stays lossless. The output is in `image_transport`'s formats: its stock `compressed` and
  `compressedDepth` plugins decode it back to `rgb8` and `16UC1`.

<p align="center">
  <img src="docs/media/dock1.gif" width="49%" alt="Robot driving to a bin it detected, rendered top-down">
  <img src="docs/media/rviz_dock1.gif" width="41%" alt="The same recording in RViz2, following the robot">
</p>

## Quick start

Only Docker is needed on the host. The image contains ROS 2 Jazzy and every dependency.

```bash
./dev.sh image                  # ROS_DISTRO=lyrical ./dev.sh image works too
./dev.sh build && ./dev.sh test # colcon build + 69 test cases

# DATA is mounted read-only at /data in the container
export DATA=~/recordings
./dev.sh run bagbridge info /data/run.bag --notes
./dev.sh run bagbridge convert /data/run.bag -o out/run --preset zstd_fast
./dev.sh run bagbridge convert /data/run.bag -o out/small -t jpeg -t png -t voxel=0.02  # see below
./dev.sh run bagbridge batch /data -o out/all -j 8
./dev.sh run bagbridge verify out/run
./dev.sh run bag_render out/run -o run.mp4 --speed 2
./dev.sh shell                  # or work interactively
```

### Custom message types

ROS1 bags embed the full definition of every message type they contain. `msggen` turns those into
ROS 2 interface packages, so the converted bags can be played, subscribed to and inspected with
the normal ROS 2 tools:

```console
$ bagbridge msggen /data -o src
scanned 1039 bag(s)
generated src/ar_track_alvar_msgs (2 types; depends on geometry_msgs, std_msgs)
generated src/object_msgs (6 types; depends on geometry_msgs, sensor_msgs, std_msgs)
merged diverging message versions:
  - object_msgs/Object: added field 'object_msgs/PointWithLabel[] keypoints' from another version
  - object_msgs/Object: field 'image' is sensor_msgs/Image in another version, keeping sensor_msgs/CompressedImage
  - object_msgs/Objects: added field 'std_msgs/Header header' from another version
next: colcon build --packages-select ar_track_alvar_msgs object_msgs
```

[`src/object_msgs`](src/object_msgs) and [`src/ar_track_alvar_msgs`](src/ar_track_alvar_msgs)
in this repository were generated exactly like that. Conversion does not depend on them: a
type with no ROS 2 package is derived from the bag on the fly, and its schema is embedded in
the MCAP file, so Foxglove can decode it anyway.

### Making the data smaller while converting

Most of the 300 GB are raw RealSense frames. `--transform NAME[=ARG][@TOPIC_REGEX]` processes
messages on the way to rosbag2. Transforms are applied in order, each only to topics it can handle:

| Transform | Applies to | Result |
|---|---|---|
| `jpeg[=QUALITY]` | `sensor_msgs/Image`, 8-bit | `CompressedImage` on `<topic>/compressed` (default quality 90) |
| `png[=LEVEL]` | 8-bit and 16-bit depth images | lossless; depth goes to `<topic>/compressedDepth` |
| `voxel=SIZE` | `PointCloud2` with float x/y/z | one point per voxel, NaNs dropped |
| `throttle=HZ` | any topic | at most HZ messages per second of bag time |

`-t jpeg -t png` compresses colour as JPEG and whatever images remain (depth) as PNG. The encoding
is read from each topic's first message. The output uses `image_transport`'s topic names and
format strings, so `image_transport` subscribers (RViz's image display, `republish`) decode it unchanged.

### Controlling playback

The player is a managed node. With `autostart:=false` a lifecycle manager (or you) drives it, and it
exposes the same services as `ros2 bag play`:

```console
$ ros2 run bagbridge ros1_bag_player --ros-args -p bag:=/data/run.bag -p autostart:=false -p start_paused:=true
$ ros2 lifecycle set /ros1_bag_player configure     # opens the bag, creates the publishers
$ ros2 lifecycle set /ros1_bag_player activate
$ ros2 service call /ros1_bag_player/play_next rosbag2_interfaces/srv/PlayNext
rosbag2_interfaces.srv.PlayNext_Response(success=True)
$ ros2 service call /ros1_bag_player/seek rosbag2_interfaces/srv/Seek "{time: {sec: 1567529892}}"
$ ros2 service call /ros1_bag_player/burst rosbag2_interfaces/srv/Burst "{num_messages: 5}"
rosbag2_interfaces.srv.Burst_Response(actually_burst=5)
$ ros2 service call /ros1_bag_player/resume rosbag2_interfaces/srv/Resume
```

Deactivating holds playback without losing the position. Cleanup releases the bag, so a new
`bag` parameter can be configured into the same node. `seek` also works after the end of the
bag, while paused, and while playing.

### Visualisation

```bash
./dev.sh image desktop
# ROS1 bag, played directly:
./dev.sh rviz /data/run.bag rate:=0.5
# or a converted bag:
./dev.sh rviz out/run loop:=true images:=false
# only the 3D view, no panels (how the GIFs above were recorded)
./dev.sh rviz /data/run.bag images:=false panels:=false
```

The launch file generates the RViz config from the bag's topics (maps and costmaps with the right
QoS, point clouds, markers, images, tracked objects), starts the matching player and turns
`object_msgs`/`ar_track_alvar_msgs` into markers with the `objects_to_markers` component. MCAP
output also opens directly in [Foxglove](https://foxglove.dev).

On a machine without a display, `bag_render` produces the same picture as a video.
The GIFs above come from it.

## The papers

The data comes from two papers: a detection and tracking framework for mobile robots (ICINCO 2020)
and context-aware social navigation (ICINCO 2021). [docs/papers](docs/papers) explains both with
diagrams and animations rendered from the recordings, next to the numbers reproduced from the
raw bags.

<p align="center"><img src="docs/media/proxemics_straight.gif" width="80%" alt="A person walks straight at the robot: CASN (left) avoids early and wide, SNL (right) passes close"></p>

## Porting the original evaluation

The thesis results came from Python scripts written against ROS1. [`bagbridge_eval`](src/bagbridge_eval)
ports them to C++/ROS 2: CLEAR-MOT tracking metrics (offline, and as a live node composed with the
ROS1 bag player), the marker calibration, and the proxemics analysis with its figures. To check the
port, the **original scripts run unmodified** on the same recordings in a container with the
library versions of the time; all 1,062 tracking values and 187 proxemics numbers match. That
exercise also uncovered how sensitive the original metrics were to message order and to the missing
matching gate. See [docs/evaluation.md](docs/evaluation.md).

## How it works

```
             ┌───────────────────────── bagbridge_core (plain C++20, no ROS) ─────────────────────────┐
  .bag ──mmap──▶ Ros1Bag ──▶ MessageView ──▶ MessagePlan::translate ──▶ CDR bytes
               │  index / re-index             ▲  compiled once per (ROS1 type, ROS2 type)
               │  none · bz2 · lz4             │
               │  k-way merge by time       Translator ◀── SpecRegistry(ROS1, from the bag)
               │                                       ◀── SpecRegistry(ROS2, ament index / msggen / derived)
             └────────────────────────────────────────────────────────────────────────────────────────┘
  bagbridge (ROS 2): BagSession ─┬─▶ TopicPipeline ─▶ rosbag2_cpp::Writer (+ schemas)   convert / batch
                                 ├─▶ rclcpp::GenericPublisher + /clock, lifecycle       ros1_bag_player
                                 └─▶ rclcpp::SerializationBase + introspection          verify
  bagbridge_viz: rosbag2_cpp::Reader ─▶ rclcpp::Serialization<T> ─▶ TopDownRenderer (tf2 + OpenCV)
```

Design points worth discussing:

- **Structural translation instead of hand-written converters.** Each pair of ROS1/ROS2 types is
  compiled once into a plan that streams ROS1 bytes straight to CDR, with no intermediate object
  tree. Fields are matched by name (exact → snake_case → case-insensitive), so the real ROS1→ROS2
  differences fall out of the definitions:
  `Header.seq` is dropped, `time`/`duration` become `builtin_interfaces` messages (negative
  durations are normalised), `CameraInfo.K` becomes `k`, and fields added in ROS 2 are filled from
  their `.msg` defaults (`Marker.texture`, `mesh_file`, …). Primitive arrays (images, clouds) are
  one aligned `memcpy`. Plans are immutable, so translation is thread-safe.
- **CDR details that matter.** 8-byte alignment relative to the encapsulation header, NUL-terminated
  strings, and no padding before empty sequences (matching Fast-CDR). `verify` checks all of this
  against the real middleware.
- **Schema drift.** My `object_msgs/Objects` changed three times during the PhD. `msggen` weights
  the versions by how many bags use them and merges them into a superset. During conversion, an
  older version maps onto it: missing fields are defaulted, and fields whose type changed are
  dropped with a note (or rejected with `--strict`). Nested messages only map onto types with the
  corresponding name, so an `Image` is never silently reinterpreted as a `CompressedImage`.
- **Bags as found in the wild.** Chunks can overlap in time and messages inside a chunk are in
  arrival order. Reading is a k-way merge that only decompresses a chunk once the merge reaches it,
  so memory stays bounded. Bags whose recorder was killed before writing the index (`.bag.active`)
  are re-indexed by scanning, keeping every complete chunk.
- **Untrusted input.** Bags and their embedded definitions come from wherever they were found, so
  the reader never sizes an allocation from a header field it cannot check. Decompression grows
  its buffer with the data actually produced, and counts are checked against the record that
  holds them. The parser rejects what `genmsg`/`rosidl` would reject. Fuzzing found all three
  problems (see Testing).
- **ROS1 semantics in ROS 2.** Latched topics become `transient_local` publishers (recorded in the
  rosbag2 metadata too), so late subscribers such as RViz still get the map. ROS1 frame ids with a
  leading `/` are cleaned up before they reach tf2.

## Repository layout

```
src/bagbridge_core/    ROS-independent library: bag reader, .msg parser, CDR translator (+ tests, fuzz targets, real definitions as fixtures)
src/bagbridge/         CLI, BagSession, converter + transforms, msggen, verify, ros1_bag_player lifecycle component, launch
src/bagbridge_viz/     TopDownRenderer, bag_render, objects_to_markers component, RViz launch + config generator
src/bagbridge_eval/    evaluation ports: CLEAR-MOT, assignment solver, calibration, proxemics, live evaluator, validation harness
src/object_msgs/       generated by `bagbridge msggen` (3 versions merged)
src/ar_track_alvar_msgs/  generated by `bagbridge msggen`
```

## Testing

- **69 GoogleTest cases**: `.msg` parsing in both dialects, CDR layout down to the byte, every
  compression, overlapping and truncated bags, schema drift, transforms, and an end-to-end test.
  That test builds ROS1 bags from the exact definitions recorded in the real bags, converts them,
  and deserializes the result with the real ROS 2 type support. The player tests drive every
  lifecycle transition and rosbag2 service through real service clients.
- **Fuzzing** (libFuzzer + ASan + UBSan, `./dev.sh fuzz`): three targets for the code that reads
  untrusted input, the bag reader (all compressions, re-indexing), the `.msg` parser, and the
  translator with every real message type. The parser target also checks a property: what
  `msggen` writes must parse back to the same definition. The first runs found three bugs:
  - a chunk header could make the reader allocate up to 4 GB, sized from its declared
    uncompressed size;
  - an index record's count could reserve up to 32 GB;
  - the parser accepted names and constants that ROS's own tools reject, so `msggen` could
    generate packages that do not build.

  Each crashing input is kept in `fuzz/regressions/` and replayed by the normal test suite.
- **CI** (GitHub Actions): Jazzy and Lyrical with `-Werror`, the core and all fuzz inputs under
  ASan + UBSan, two minutes of fuzzing per target, and clang-tidy.
- The test bag writer (`bagbridge/core/testing.hpp`) can produce any compression, chunking or
  corruption a test needs.

## Roadmap

- Play derived types without building `msggen` packages, via `rosidl_dynamic_typesupport`.
- The same transforms in the player, so a bag can be replayed at lower bandwidth.
- Reverse direction (rosbag2 → ROS1 bag) for legacy tooling, and pybind11 bindings for the core.

## License

Apache-2.0
