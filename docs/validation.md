# Validation and reproducibility

[Overview](../README.md) · [Control law](control.md) · [ROS 2 demos](ros2.md) · [Contributing](../CONTRIBUTING.md)

A visually plausible trajectory can hide a sign error. The tests check
kinematics, the optimizer and the feedback loop separately. They also compare
the complete C++ command against recorded states of the original simulator.

## Repeat the standalone checks

Build in `build/` as shown in the [quick start](../README.md#reproduce-the-experiment).
Run one 10 s cycle at 100 Hz from the repository root.

```bash
ctest --test-dir build -V
./build/examples/neo_demo --robot panda --compare --geometry --csv build/panda.csv
python3 tools/check_trace.py build/panda.csv
```

Expected output from the checker on the Panda trace

```text
1000 samples verified. Closest sphere gap 26.7 mm, baseline -71.7 mm, active for 595 ticks.
```

The [scenario](../examples/scenario.hpp) generates the moving target by
evaluating forward kinematics along a periodic joint trajectory. Four spheres
move around the home flange. Their velocities predict the next sample over
one 10 ms step. The controller sees only the current pose and scene. The full
paths in RViz are visual aids.

With `--compare`, a second integrator starts at the same angles and tracks
the same poses with the same joint, floor and self-collision constraints.
It receives no external obstacles. Both arms are measured against the four
spheres at every tick. A negative gap indicates overlap of the collision
volumes. The baseline continues through these virtual overlaps.

## Reference run

These results come from the standalone Release build with GCC 13 and Eigen 3.4
on Ubuntu 24.04 x86-64. Position and orientation errors are the means of
their norms over 1,000 command ticks. They include the initial approach.
For the Panda, the flange starts 546.4 mm from the target. Avoidance can
increase the tracking error even after that initial approach.

| Preset | Mean error (mm) | Mean angle (rad) | Min. sphere gap (mm) | Without sphere input (mm) | Min. overall gap (mm) | Active ticks |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `panda` | 100.7 | 0.1637 | 26.7 | -71.7 | 17.4 | 595 |
| `ur5e` | 160.8 | 0.1682 | 26.6 | -110.3 | 13.6 | 778 |
| `iiwa14` | 92.6 | 0.2129 | 26.6 | -50.5 | 26.6 | 479 |
| `axis09` | 68.2 | 0.1539 | 20.2 | -27.9 | 20.1 | 362 |

The sphere columns measure the smallest surface gap between a link capsule
and a sphere at command ticks. The overall gap also covers the floor, selected
self-pairs and intermediate samples checked before accepting a step. An active
tick has at least one binding obstacle constraint. ROS scheduling and feedback
delays can change these values in RViz. The [release check](../tools/release.py)
reruns all four cases and rejects discrepancies in this table or in the
Panda sphere gaps reported in the README.

Use `--fixed` for the separate [simulator reference](#where-the-javascript-data-came-from)
with a fixed goal, one oscillating sphere and one stationary sphere. Only that
scenario is tested for convergence to a stationary pose.

## Evidence by layer

| Test | Independent check | Acceptance |
| --- | --- | --- |
| [`geometry`](../tests/geometry.cpp) | Central differences of flange pose at 32 configurations per arm, antipodal quaternions and degenerate segments | Worst Jacobian column error below 10⁻⁸ |
| [`solver`](../tests/solver.cpp) | Enumerate candidate active sets in 400 two-variable QPs and solve full saddle-point systems. Construct 400 more QPs in 6–9 variables from known KKT solutions | Velocity error below 10⁻⁷ and residual below 10⁻⁸ on those QPs. Reject contradictory bounds and indefinite costs |
| [`simulator`](../tests/simulator.cpp) | Replay 32 independent JavaScript states, eight per arm | Matching active count, velocity error below 10⁻⁶ rad/s and gradient and slack errors below 10⁻⁷ |
| [`controller`](../tests/controller.cpp) | Run all four presets with fixed and moving targets. Exercise invalid dimensions, infeasible commands and near-contact inputs | Fixed reaches finish below 10⁻⁴ m and 10⁻⁴ rad. Over two moving cycles at least three obstacles constrain each arm, sampled gaps stay positive and every baseline overlaps. Rejections return zero commands |
| [CLI](../tests/CMakeLists.txt) | Four comparison runs, a fractional tick count and missing output for geometry export | Successful rollouts and nonzero exit for bad input |
| [External consumer](../examples/consumer) | Configure a separate CMake project against an installed prefix | Link `neo::core` and produce the requested direction of motion |
| [Feedback faults](../ros/test/test_feedback.py) | Publish reordered, missing, duplicated, stale, future or malformed inputs over DDS | Reordered joints give the same command. Fault cases require three consecutive zero commands with the expected status and successful recovery |
| [Installed demo and mock](../ros/test/test_demo.py) | Observe commands, feedback, diagnostics, markers and TF on Panda, UR5e, iiwa 14 and the Panda mock | Fixed targets converge below 2 mm and 0.01 rad for both the controller and the independent URDF transform. The moving Panda test checks at least 1,000 target samples, five paths and active avoidance |

Two near-contact tests check the direction of recovery. One brings two
Panda wrist capsules close together and the other lowers a link towards
the floor. Both require the correct row to bind and the actual separation
to increase after integrating the command.

One failure case places a fast sphere on a path through the fixed pedestal.
The signed gaps at both endpoints are positive. Intermediate samples catch
the crossing. Another case reverses the velocity of an approaching obstacle
without moving its centre. This checks the sign of the environment velocity
in the damper.

The standalone suite has ten CTest entries. A ROS build adds six launch
tests. Some versions of `colcon test-result` also count the nested Python
results. Use `ctest -N` in the package build directory to list distinct entries.

## Trace schema

Each row is sampled at the beginning of a tick. The default trace ends at 9.99 s.
The summary printed by the executable includes the final integration to 10.00 s.

| Fields | Meaning |
| --- | --- |
| `time_s`, `x_m`, `y_m`, `z_m` | Simulation time and flange coordinates in the base |
| `obstacle_y_m` | Current y coordinate of the first sphere |
| `position_error_m`, `orientation_error_rad` | Norms of the translation and rotation errors |
| `clearance_m`, `sphere_gap_m` | Overall and external clearance at this tick, before integration |
| `swept_gap_m` | Minimum overall gap across the current tick and its sampled substeps |
| `manipulability_m3` | Full six-row Yoshikawa measure |
| `active_obstacle`, `kkt` | Binary indicator of a binding sphere row and the unscaled KKT residual |
| `qN_rad`, `dqN_rad_s` | Measured angle and issued velocity for joint N, numbered from one |
| `unaware_sphere_gap_m` | External gap of the baseline, only with `--compare` |

The checker expects `--compare --geometry`. The latter adds the goal position, sphere centres,
link endpoints and collision radii, all in metres. The first link begins at
the base origin. With `--compare`, the second set of endpoints has the
`unaware_` prefix. The [trace checker](../tools/check_trace.py) reconstructs
both gaps from these primitives for each sample of the moving Panda trace.
It checks finite values, timestamps, joint integration, solver residuals,
target and obstacle motion, minimum distances and active ticks.

## Timing

The reported p50 and p95 measure elapsed time around `Controller::step` only.
They exclude CSV output, baseline computation and middleware. For comparisons,
keep the CPU, compiler flags, model, input sequence and system load fixed.
These percentiles do not establish a worst-case bound.

## Where the JavaScript data came from

[simulator.csv](../tests/data/simulator.csv) records ticks 0, 9, 21, 33, 40,
65, 110 and 250 for each preset. Joint vectors are zero-padded to nine values.
The C++ test starts each sample from its recorded angles to avoid accumulating
roundoff across the replay. On the reference build the largest joint velocity
difference was about 8.42 × 10⁻¹¹ rad/s. Nineteen samples had active constraints.

The [exporter](../tools/export_reference.cjs) evaluates
[six local scripts](../CREDITS.md#source-of-the-simulator-fixtures) from
the portfolio in a fixed order. The [digest](../tests/data/simulator.sha256)
covers the concatenated JavaScript sources with LF line endings. It identifies
the original implementation used to generate the fixtures. It is not a digest
of the CSV. The live site can evolve independently.

The data is committed. Normal builds and CI require neither Node.js nor a
portfolio checkout. To refresh after an intentional reference change, use
Node.js 20+ and a trusted local copy of the original portfolio. The export
executes JavaScript and replaces both fixture files. Review the diff before
accepting it.

```bash
node tools/export_reference.cjs /path/to/portfolio
git diff -- tests/data
ctest --test-dir build --output-on-failure -R simulator
```
