# ROS 2 Jazzy lab

[Overview](../README.md) · [Control law](control.md) · [Validation](validation.md)

Use an isolated ROS domain for these simulations. Both launchers provide a
complete feedback loop. Only the mock stack needs `ros2_control`. Neither
launcher connects to a robot driver.

## Build the package

Use a sourced ROS 2 Jazzy environment on Ubuntu 24.04 (Linux or WSL 2).
Run the following commands in a colcon workspace with this repository in `src/neo_controller`.

```bash
rosdep install --from-paths src/neo_controller --ignore-src -y
colcon build --packages-select neo_controller --cmake-args -DCMAKE_BUILD_TYPE=Release -DNEO_WITH_ROS2=ON
source install/setup.bash
ros2 interface show neo_controller/msg/Scene
```

In each terminal used below, source the workspace and choose the same unused
[ROS domain](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Domain-ID.html).
Localhost discovery reduces accidental discovery on a shared network. The
examples assume no other publishers in the selected namespaces.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## 1. Explore the fast demo

```bash
ros2 launch neo_controller demo.launch.py model:=panda
```

Choose `panda`, `ur5e`, `iiwa14` or `axis09`. The default namespace is
`neo_demo`. The [scenario](../examples/scenario.hpp) moves a 6D target and four
spheres in a repeating 10 s cycle. The first nonzero command starts the
clock. The scenario integrates the last valid velocity at the configured
period, publishes joint feedback, stops integrating expired commands and
rejects steps outside the model's joint limits.

Pass `moving:=false` to either launch file to use the fixed reference pose
with one moving and one stationary obstacle. For a synchronized start, use
`start_paused:=true`, then send `ros2 topic pub --once /neo_demo/start std_msgs/msg/Empty '{}'`
from a second terminal. The mock namespace is `/neo_mock`. Joint feedback
continues while paused. The controller issues zeros until a valid target and
scene arrive.

In another terminal, inspect commands and tracking metrics.

```bash
ros2 topic echo /neo_demo/velocity_controller/commands --once
ros2 topic echo /neo_demo/diagnostics --once
ros2 topic hz /neo_demo/joint_states
```

## 2. Run the ros2_control loop

Stop the fast demo with Ctrl+C. Start the Panda mock stack.

```bash
ros2 launch neo_controller mock.launch.py
```

```mermaid
flowchart LR
  S[Scenario] -->|PoseStamped and Scene| N[NEO node]
  N -->|rad/s| V[JointGroupVelocityController]
  V -->|velocity interfaces| M[GenericSystem]
  M -->|position interfaces| B[JointStateBroadcaster]
  B -->|JointState| N
  B -->|JointState| P[robot_state_publisher]
  P -->|TF and description| R[RViz]
  N -->|Live markers| R
  S -->|Reference paths| R
  N -->|DiagnosticArray| D[Observer]
```

The [Panda Xacro](../urdf/panda.urdf.xacro) defines seven velocity commands
and position and velocity state interfaces. The
[GenericSystem mock](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/mock_components_userdoc.html)
integrates velocity with `calculate_dynamics` enabled. A
[JointGroupVelocityController](https://control.ros.org/jazzy/doc/ros2_controllers/velocity_controllers/doc/userdoc.html)
accepts the command array in the order specified by
[controllers.yaml](../config/controllers.yaml). A separate joint state
broadcaster closes the feedback loop.

`neo_node` is a C++ ROS process outside `controller_manager`. The
[launcher](../launch/mock.launch.py) activates the broadcaster first, then the
velocity controller, before starting the NEO and scenario nodes. The scenario's own joint
integrator is disabled. To inspect the running controllers, install the optional
`ros-jazzy-ros2controlcli` package if needed.

```bash
ros2 control list_controllers -c /neo_mock/controller_manager
ros2 topic echo /neo_mock/joint_state_broadcaster/joint_states --once
ros2 topic echo /neo_mock/diagnostics --once
```

Both `joint_state_broadcaster` and `velocity_controller` should be active.
A short startup period of zero commands is expected while publishers discover
each other. The mock joint interfaces simulate kinematics without motor inertia
or communication delay.

## View the scene

```bash
ros2 run neo_controller view mock
# Or choose one arm for the joint integrator:
ros2 run neo_controller view demo --model ur5e
ros2 run neo_controller view demo --model iiwa14
ros2 run neo_controller view demo --model panda
```

Run one command at a time. The viewer waits for RViz subscriptions and
sets `start_delay:=2.0` to show the initial pose. Headless launches default
to zero delay. Add `--fixed` for the fixed goal. Close RViz to stop the launch.

- **NEO → Namespaces → Scene** shows four coloured spheres and a green target. The arrow
  points along the target's x-axis. Live markers expire after 350 ms.
- **Paths** toggles the full reference curves. Each sphere follows its own
  colour. Green traces the commanded flange position. These curves come
  from the [scenario publisher](../ros/scenario.cpp), independently of the
  actual arm motion. They remain available to late subscribers.
- **NEO → Namespaces → Capsules** overlays the collision model. Distances
  are calculated from the capsules. The [RViz preset](../config/neo.rviz)
  uses the ROS meshes for display only.

The [adapter](../ros/neo_description.py) maps the [ROS models](../CREDITS.md#ros-descriptions)
to `joint_1` through `joint_N`. Inspect the controlled pose with
`ros2 run tf2_ros tf2_echo base_link neo_tip` in the same ROS domain.

| Preset | Correspondence with the numerical model |
| --- | --- |
| `panda` | `neo_tip` is the flange at `panda_link8`. Fingers are fixed 40 mm apart for display and excluded from collision checks |
| `ur5e` | The DH origin coincides with UR's `base`, rotated 180° from its ROS base. The last DH frame coincides with `wrist_3_link` |
| `iiwa14` | Joint 4 uses the simulator's opposite sign. Its 126 mm terminal offset puts `neo_tip` 26 mm behind the URDF flange |
| `axis09` | Original numerical model, available through the headless launch only |

## Interface contract

All topic names below are relative to the node namespace. Only the feedback
topic is remapped in the mock stack. The three input messages are the most
recent complete snapshots received, with independent age checks.

| Direction | Topic | ROS type | Contract |
| --- | --- | --- | --- |
| In | `joint_states` | `sensor_msgs/msg/JointState` | Unique required names with positions in rad. Order is arbitrary. Best effort, depth 1 |
| In | `target_pose` | `geometry_msgs/msg/PoseStamped` | Flange position in m and unit quaternion in the base frame. Reliable, depth 1 |
| In | `obstacles` | [`neo_controller/msg/Scene`](../msg/Scene.msg) | Fresh snapshot of 0–8 [moving spheres](../msg/MovingSphere.msg). Reliable, depth 1 |
| Out | `velocity_controller/commands` | `std_msgs/msg/Float64MultiArray` | Ordered joint velocities in rad/s, one per configured name. Reliable, depth 1 |
| Out | `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Status changes and reports at approximately 10 Hz. Reliable, depth 5 |
| Out | `markers` | `visualization_msgs/msg/MarkerArray` | Collision volumes and current goal. Reliable, depth 1 |
| Scenario out | `paths` | `visualization_msgs/msg/MarkerArray` | Reference curves. Reliable, transient local, depth 1 |
| Scenario in | `start` | `std_msgs/msg/Empty` | Release the startup pause when `start_paused` is true |

A scene carries a single timestamp and frame. Each sphere has a centre in m,
a positive radius in m and a velocity in m/s. A fresh empty array explicitly
declares a clear scene. A missing message is a fault. Obstacles are propagated
from the observation time to the control tick at constant velocity. The node
does not transform frames or synchronize different clocks.

### Startup parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `model` | `panda` | One of the four presets. The mock stack uses the Panda |
| `joint_names` | `joint_1` … `joint_N` | Non-empty, unique names in DH and command order |
| `base_frame` | `base_link` | Exact frame for goals and scenes, no leading slash |
| `period_ms` | 10 | Wall timer and prediction horizon, 2–100 ms |
| `timeout_ms` | 100 | Maximum age for each input, at least two periods and at most 1000 ms |
| `manipulability_gain` | 1.0 | Nonnegative secondary objective gain on `neo_node` |
| `simulate_feedback` | `true` | Only on `neo_scenario`. Disabled by the mock launcher |
| `moving` | `true` | On `neo_scenario`, switch between the repeating scene and the fixed reference reach |
| `start_paused` | `false` | Withhold goals and scenes until the first `start` message |

Parameters in this table are read-only after startup. For a custom simulated
source, run the controller on its own in a fresh namespace and publish all
three inputs. The example disables the secondary objective for comparison.

```bash
ros2 run neo_controller neo_node --ros-args -r __ns:=/neo_experiment \
  -p model:=panda -p manipulability_gain:=0.0
```

Use [scenario.cpp](../ros/scenario.cpp) as the example publisher. Keep the goal
and scene streams alive even when their values do not change. `JointState` may
contain extra joints, up to 128 names in total. A missing or duplicated required
name, a mismatched position count or a nonfinite required angle is rejected.

## Diagnose a stopped arm

A successful report includes `position_error_m`, `orientation_error_rad`,
`gap_m`, `manipulability_m3`, `active_constraints`, `active_obstacle_rows` and
`kkt_residual`. The gap is the minimum over floor, selected self-pairs and
external objects. A positive `active_obstacle_rows` count means that one
or more obstacle constraints bind at the current control step. Read
`status[0].message` on error.

| Message | What to check |
| --- | --- |
| `invalid or stale joint state` | Names, positions, broadcaster topic and clock. The mock uses `joint_state_broadcaster/joint_states` |
| `invalid or stale target` | Exact frame, positive increasing stamp and unit quaternion |
| `invalid or stale scene` | Fresh complete snapshot, valid radii, frame and clock |
| `late tick` or `control deadline exceeded` | More than three periods elapsed between ticks or control computation exceeded one period. Check CPU usage and the wall timer |
| `insufficient initial clearance` or `predicted contact` | Inspect the [collision model and margins](control.md#inequalities) |
| `infeasible constraints` | The current posture and obstacle motion admit no command under the solver's tolerances |

The [input checks](../ros/inputs.hpp) reject duplicate, reversed, zero and
future timestamps. Both the ROS source age and steady time since receipt must
stay within the timeout. A backwards ROS clock jump clears history. Use normal
wall time for the demos.

The [node](../ros/node.cpp) publishes a zero vector on every fault tick while
it runs and resumes after all inputs and the solution are valid. A process
crash or disconnected DDS link can prevent that zero from arriving. A drive or
downstream controller would require its own independent timeout and stop
mechanism. The mock demo provides no hardware safety function.

## Run the integration tests

Stop the demos and use a separate unused domain. Run from the workspace root.

```bash
colcon test --packages-select neo_controller \
  --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
```

The [launch tests](../ros/test) inspect the actual messages for both loops.
They also interrupt streams, send malformed data and confirm recovery.
Each test writes its ROS logs under `build/neo_controller/ros-tests/<test>/log/`
in the workspace. This also supports headless runners without a home directory.
The [validation guide](validation.md) lists the acceptance thresholds.
