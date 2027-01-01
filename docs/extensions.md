# Extensions: add your own code to a run

An extension is a Python class that takes part in a run, with or without ROS 2: it can change or drop scans, read other
topics of the log, follow the poses and propose loops. Neither the package nor the C++ code has to be changed.

> An extension is a program. Load only code you trust.

```python
# skip_dark.py
from lidarslam.extension import Extension, select

class SkipDark(Extension):
    """Leaves out points with a low intensity."""

    def __init__(self, below=2.0):
        self.below = below

    def on_scan(self, scan):
        return select(scan, scan.field('intensity') >= self.below)
```

```bash
python3 -m lidarslam map <log> --odometry-params odometry.yaml --backend-params graph.yaml --out out \
  --extension skip_dark.py --extension-param SkipDark.below:=5
```

`--extension` takes a file or a module (`my_package.my_module`), with `:Class` if it holds several extensions, and
can be repeated: they are called in that order. `--extension-param Class.name:=value` sets an argument of the
constructor. From Python, pass objects: `mapping.run(..., extensions=[SkipDark(below=5)])`; `odometry.run`,
`backend.run`, `live.replay` and `live.Session` take them too.

## What it can do

Write only the methods you need. `self.run` holds the command, the log, the output directory and the parameters.

| Method | Called | `odometry` | `map`, `live` | `backend` |
|---|---|---|---|---|
| `start()` | before the first message | yes | yes | yes |
| `topics(available)` | names more topics of the log to read | yes | yes | yes |
| `on_message(topic, message, log_time_ns)` | for each message of those topics | yes | yes | yes |
| `on_imu(imu)`, `on_scan(scan)` | before the odometry gets it | yes | yes | |
| `on_odometry(output)` | for each registered scan | yes | yes | |
| `on_pose(pose)` | with the corrected live pose | | `live`; `map` with `causal_trajectory_output` | with `causal_trajectory_output` |
| `propose_loops(submaps, loops, points)` | once, before the final pose graph | | yes | yes |
| `finish(summary)` | after the outputs are written | yes | yes | yes |

- `on_scan`, `on_imu` and `on_message` return `None` to keep the message, another message to use instead, or `DROP`.
- `on_message` gets messages of any type `rosbags` can read. If the run reads that topic too (GNSS, barometer), it
  uses what `on_message` returns, so a bad fix can be dropped.
- `self.run.stop('why')` reads the log no further and finishes the map with what was read.
- What `finish` returns appears in the run's summary, under `extensions`.
- A method the command does not call gives a warning. An exception ends the run.

Everything runs in the thread that reads the log, one call after the other. The same log gives the same output if the
extension does the same each time, but a slow one slows the run: `live --realtime` then falls behind.

## Proposing loops

`propose_loops` returns `Loop(from_, to, pose, search_radius_m)`: two submaps and roughly how the second lies to the
first. The scans around both are aligned near that guess, and a loop that does not fit is left out with a warning. The
accepted ones are in `proposed_loop_edges.csv`; give that file as `added_loop_edges_path` to repeat them without the
extension. `search_radius_m=0` takes a pose without a check, and `firm=True` protects it from the robust kernel and
from pruning.

**A fit does not prove that two scans show the same place.** Corridors and aisles repeat. A first version of the
example below looked only at how alike two scans were, and in two simulated drives through corridors it joined wrong
places and bent a map with 0.1 to 0.4 m of error by 8 to 9 m. Check a proposal against something else as well, such as
how far the odometry can have drifted.

## In ROS 2

Both ways need the `lidarslam` Python package (`pip install ./core`) next to ROS 2.

**[`lidarslam_lifelong`](https://github.com/rsasaki0109/lidar_slam/tree/develop/ros/lidarslam_lifelong)** runs odometry
and mapping in one node and calls the same methods as `live`. In its parameter file:

```yaml
extensions: ['/home/me/crop_box.py']
extension_params: ['CropBox.low:=[-0.8, -0.5, -1.0]', 'CropBox.high:=[0.4, 0.5, 0.6]']
```

`propose_loops` is called once, when the session is finished. Scans pass through `on_scan` before the odometry, the
map and Nav2 get them, except the points that `scan_min_range` keeps for Nav2.

**`graph_based_slam`** is a C++ node, so a second node calls the extensions, and only `propose_loops`, `start` and
`finish`:

```bash
ros2 run graph_based_slam extension_node --ros-args \
  -p extensions:="['examples/extensions/look_alike_loops.py']" -p every:=10
```

It calls `propose_loops` during the drive, after every `every` submaps and when none has come for `idle_sec` (5 s).
A pair that was proposed once is not tried again. Start it in the namespace of `graph_based_slam`; it can come later,
and still gets every submap.

In both nodes:

- **An extension that raises is switched off** with an error in the log, and the node goes on without it.
- `self.run.node` is the rclpy node, to publish or subscribe with: `topics` and `on_message` are not called, as there
  is no log. Its callbacks come from another thread than the methods above, so protect what both use.

`look_alike_loops.py` was run this way on the four Oxford Spires recordings [below](#examples), with the loop search off.
The corrected trajectory had the same ATE as with the extension after the drive, to 1 mm, twice each at five times the
speed of the recording, and once at its own speed on keble-college-05. Every accepted loop agreed with the ground truth to 4 cm. Which of several neighbouring loops it
takes depends on the timing. One registration took up to several seconds on keble-college-05, so at five times the speed
its last loops came after the end of the drive. It has not been run on a robot. Raw results:
`bench_report/data/extension_node_2027-01-01/`.

### Loops from any program

The two interfaces behind it are open to other nodes, also in C++ (`lidarslam_msgs`):

| Name | Type | |
|---|---|---|
| `new_submap` | topic, `NewSubMap` | every submap with its cloud, once the loop search has been through it, and the loops so far |
| `add_loop` | service, `AddLoop` | two submaps and a guess; the scans are aligned near it, and the answer says if the loop was taken, and why not |

`new_submap` starts at the first submap when the first subscriber comes; a second one gets only what follows. An
accepted loop corrects the map at once. Loops can also be added by hand:

```bash
ros2 service call /add_loop lidarslam_msgs/srv/AddLoop "{from_index: 3, to_index: 210, search_radius_m: 2.0}"
```

## Examples

In [`examples/extensions/`](https://github.com/rsasaki0109/lidar_slam/tree/develop/examples/extensions):

- `crop_box.py` takes a box around the sensor out of every scan, such as the robot's own body.
- `look_alike_loops.py` proposes loops where two submaps look alike (Scan Context) and the odometry's drift allows it.

`look_alike_loops.py` alone, with the backend's own loop search off, on four Oxford Spires sequences (ATE RMSE in metres):

| Sequence | odometry | loop search | extension only | its loops |
|---|---|---|---|---|
| bodleian-library-02 | 0.790 | 0.172 | 0.191 | 1 |
| blenheim-palace-05 | 0.152 | 0.035 | 0.033 | 2 |
| observatory-quarter-01 | 0.126 | 0.124 | 0.126 | 4 |
| keble-college-05 | 0.052 | 0.050 | 0.050 | 11 |

All 18 loops agree with the ground truth to 4 cm, and the settings were not tuned on these recordings.

In simulation it did harm. In 16 drives through corridors and short aisles it added no loop, right or wrong. In long
rows of equal aisles it added a wrong loop in 4 of 4 drives, and the error grew from 0.11-0.35 to 0.63-1.01 m: there the
next aisle is within what the odometry's drift allows. So it is an example to start from, not a better search than the
built-in one, and not for warehouses. Raw results and script: `bench_report/data/extensions_2026-12-31/`.

## Limits

- `graph_based_slam` takes only loops from extensions, and `scanmatcher` and the RKO-LIO node take nothing.
- An extension cannot add its own constraints to the odometry or the pose graph, other than loops.
- GLIM's modules are C++ libraries and cannot be loaded.
