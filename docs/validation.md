# Validation and reproducibility

[Overview](../README.md) · [Control law](control.md) · [ROS 2 demos](ros2.md) · [Contributing](../CONTRIBUTING.md)

A visually plausible trajectory can hide a sign error. The tests check
kinematics, the optimizer and the feedback loop separately. They also compare
the complete C++ command against recorded states of the original simulator.

## Repeat the standalone checks

Build in `build/` as shown in the [quick start](../README.md#reproduce-the-experiment),
then run the following commands at the repository root.

```bash
ctest --test-dir build -V
./build/examples/neo_demo --robot panda --steps 500 --compare --csv build/panda.csv
python3 tools/check_trace.py build/panda.csv
```

The expected check ends with this line.

```text
500 samples verified. Closest sphere gap 48.9 mm, baseline -17.1 mm, active for 46 ticks.
```

The two runs begin from identical joint angles and use the same stationary
goal. They share the same controller configuration, velocity limits, floor
and self-collision geometry. Only the comparison run omits the external
spheres from `Controller::step`. Both trajectories are measured against the
same moving scene after each observation. The baseline continues through a
virtual overlap so that the comparison remains measurable.

[Scenario](../examples/scenario.hpp) defines the start as the home angles minus
a fixed offset, and the goal as the flange pose at home plus that offset. One
sphere oscillates along $y$ with displacement $-0.06L\sin(1.7t)$ in metres.
Its supplied velocity reaches the next analytic sample exactly under linear
prediction. The other sphere is stationary. $L$ is the arm's characteristic
length in metres and $t$ is time in seconds. Runs advance by 10 ms per tick.

## Reference run

![Gap to the nearest sphere over the first second, with and without sphere input.](clearance.png)

These values come from the release build with GCC 13 and Eigen 3.4 on
Ubuntu 24.04 x86-64. The final pose is measured **after** 500 integration steps.
Results are rounded and solver timings are deliberately excluded.

| Preset | Position error (mm) | Angle error (rad) | Min. sphere gap (mm) | Min. overall gap (mm) | Ticks with active sphere rows |
| --- | ---: | ---: | ---: | ---: | ---: |
| `panda` | 0.00357 | 5.71 × 10⁻⁶ | 48.91 | 17.37 | 46 |
| `ur5e` | 0.00413 | 5.68 × 10⁻⁶ | 62.72 | 9.86 | 53 |
| `iiwa14` | 0.00501 | 9.81 × 10⁻⁶ | 44.10 | 44.07 | 45 |
| `axis09` | 0.00309 | 2.01 × 10⁻⁵ | 40.64 | 40.61 | 37 |

The sphere gap only measures external objects at command ticks. The overall
gap includes the floor, selected self-pairs and the intermediate samples
used by the acceptance check. A larger sphere gap can coexist with a smaller
self-collision gap. The numerical pose error in this ideal integrator is
unrelated to the accuracy of a physical robot.

## Evidence by layer

| Test | Independent check | Acceptance |
| --- | --- | --- |
| [`geometry`](../tests/geometry.cpp) | Central differences of flange pose at 32 configurations per arm, antipodal quaternions and degenerate segments | Worst Jacobian column error below 10⁻⁸ |
| [`solver`](../tests/solver.cpp) | Enumerate candidate active sets in 400 two-variable QPs and solve full saddle-point systems. Construct 400 more QPs in 6–9 variables from known KKT solutions | Velocity error below 10⁻⁷ and residual below 10⁻⁸ on those QPs. Reject contradictory bounds and indefinite costs |
| [`simulator`](../tests/simulator.cpp) | Replay 32 independent JavaScript states, eight per arm | Matching active count, velocity error below 10⁻⁶ rad/s and gradient and slack errors below 10⁻⁷ |
| [`controller`](../tests/controller.cpp) | Integrate all four reaches and exercise invalid dimensions, infeasible commands and near-contact inputs | Positive margins, speed and joint limits, final error below 10⁻⁴ m and 10⁻⁴ rad. Rejections return zero commands |
| [CLI](../tests/CMakeLists.txt) | Four comparison runs, a fractional tick count and missing output for geometry export | Successful rollouts and nonzero exit for bad input |
| [External consumer](../examples/consumer) | Configure a separate CMake project against an installed prefix | Link `neo::core` and produce the requested direction of motion |
| [Feedback faults](../ros/test/test_feedback.py) | Publish reordered, missing, duplicated, stale, future or malformed inputs over DDS | Reordered joints give the same command. Fault cases require three consecutive zero commands with the expected status and successful recovery |
| [Installed demo and mock](../ros/test/test_demo.py) | Observe commands, feedback, diagnostics, markers and TF on Panda, UR5e, iiwa 14 and the Panda mock | At least 11 successful reports, significant motion and convergence below 2 mm and 0.01 rad for both the controller and the independent URDF transform |

Two near-contact tests check the direction of recovery. One brings two
Panda wrist capsules close together and the other lowers a link towards
the floor. Both require the correct row to bind and the actual separation
to increase after integrating the command.

One failure case places a fast sphere on a path through the fixed pedestal.
The signed gaps at both endpoints are positive. Intermediate samples catch
the crossing. Another case reverses the velocity of an approaching obstacle
without moving its centre. This checks the sign of the environment velocity
in the damper.

The standalone suite has ten CTest entries. A ROS build adds five launch
tests. Some versions of `colcon test-result` also count the nested Python
results. Use `ctest -N` in the package build directory to list distinct entries.

## Trace schema

Each row is sampled at the beginning of a tick. The last row is at 4.99 s.
The summary printed by the executable includes the final integration to 5.00 s.

| Fields | Meaning |
| --- | --- |
| `time_s`, `x_m`, `y_m`, `z_m` | Simulation time and flange coordinates in the base |
| `obstacle_y_m` | Current y coordinate of the first sphere |
| `position_error_m`, `orientation_error_rad` | Norms of the translation and rotation errors |
| `clearance_m`, `sphere_gap_m` | Overall and external clearance at this tick, before integration |
| `manipulability_m3` | Full six-row Yoshikawa measure |
| `active_obstacle`, `kkt` | Binary indicator of a binding sphere row and the unscaled KKT residual |
| `qN_rad`, `dqN_rad_s` | Measured angle and issued velocity for joint N, numbered from one |
| `unaware_sphere_gap_m` | External gap of the baseline, only with `--compare` |

The [trace checker](../tools/check_trace.py) verifies finite values, timestamps,
the discrete joint update, minimum gap, solver residual, obstacle encounter
and convergence on the Panda comparison.

## Rebuild the figures

The optional `--geometry` switch adds the goal, the sphere centres, the end of
each link and all collision radii, in metres. The first link begins at the
base origin. With `--compare`, the trace includes a second set of link endpoints
prefixed with `unaware_`. The Python checker reconstructs both sphere gaps
independently from these primitives for every tick.

The [animation](../tools/animate.py) uses a depth buffer and orthographic rays
through the exported capsules. It replays the first two seconds with a slower
playback rate around the obstacle encounter. The animation and
[plot](../tools/plot_trace.py) need Python 3.10+, NumPy, Pillow 10+ and
Matplotlib 3.6+. These are optional development dependencies.

```bash
./build/examples/neo_demo --robot panda --compare --geometry --csv build/scene.csv
python3 tools/check_trace.py build/scene.csv
python3 tools/plot_trace.py build/scene.csv build/clearance.png
python3 tools/animate.py build/scene.csv build/reach.gif
```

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
