# ROS 2 Jazzy lab

[Overview](../README.md) · [Control law](control.md) · [Ubuntu on WSL 2](wsl.md) · [Validation](validation.md)

Use an isolated ROS domain for these simulations. Both launchers provide a
complete feedback loop. Only the mock stack needs `ros2_control`. Neither
launcher connects to a robot driver.

## Build the package

On Ubuntu 24.04, start with a [Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html),
`ros-dev-tools` and initialized `rosdep`. Run these commands from the repository
root. The build directory stays outside the checkout.

```bash
source /opt/ros/jazzy/setup.bash
export NEO_SRC="$PWD"
mkdir -p "$HOME/neo_ws"
cd "$HOME/neo_ws"
rosdep update --rosdistro jazzy
rosdep install --from-paths "$NEO_SRC" --ignore-src --rosdistro jazzy -y
colcon build --base-paths "$NEO_SRC" --packages-select neo_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DNEO_WITH_ROS2=ON
source install/setup.bash
ros2 interface show neo_controller/msg/Scene
```

If this is the machine's first use of `rosdep`, initialize it once with
`sudo rosdep init` before updating. For a conventional workspace, place the
repository under `src/` and replace `"$NEO_SRC"` with `src` throughout.

In each terminal used below, source the workspace and choose the same unused
[ROS domain](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Domain-ID.html).
Localhost discovery reduces accidental discovery on a shared network. The
examples assume no other publishers in the selected namespaces.

```bash
source "$HOME/neo_ws/install/setup.bash"
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## 1. Explore the fast demo

```bash
ros2 launch neo_controller demo.launch.py model:=panda
```

Choose `panda`, `ur5e`, `iiwa14` or `axis09`. The default namespace is
`neo_demo`. The scenario integrates the last valid velocity command at the
configured period, publishes joint feedback and supplies a goal and two
spheres. The moving sphere starts on the first nonzero command. The scenario
stops integrating an expired command and refuses a step outside the model's
joint limits. The goal stays fixed after the reach.

In another terminal, inspect commands and tracking metrics. Restart the
launcher to replay the reach.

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
  N -->|MarkerArray| R[RViz]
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

With the workspace sourced, run `python3 tools/view.py mock` from the checkout.
The viewer waits for RViz to subscribe before it starts the motion. Close RViz
to stop the simulation. Use `python3 tools/view.py demo --model iiwa14` to try
the lightweight loop. Both commands require `ros-jazzy-rviz2` and
`ros-jazzy-rviz-default-plugins`.

With `ros-jazzy-rviz2` installed, open the [RViz preset](../config/neo.rviz)
before the launch to see the full manoeuvre. Choose the command for the running
namespace.

```bash
view="$(ros2 pkg prefix --share neo_controller)/config/neo.rviz"
# Lightweight demo
ros2 run rviz2 rviz2 -d "$view"
# Mock stack, in a separate run
ros2 run rviz2 rviz2 -d "$view" --ros-args -r /neo_demo/markers:=/neo_mock/markers
```

For manual setup choose `base_link` as the fixed frame and add a `MarkerArray`
display on the appropriate `markers` topic. Cyan capsules represent the
collision model, orange spheres the obstacles and a green arrow the goal's
positive x-axis. A single arrow cannot show roll about its own axis. Markers
are emitted on successful reports when a subscriber exists and expire after
350 ms. The URDF has no visual meshes.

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
| Out | `markers` | `visualization_msgs/msg/MarkerArray` | Collision volumes and goal. Reliable, depth 1 |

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
`gap_m`, `manipulability_m3`, `active_constraints` and `kkt_residual`. The gap
is the minimum over floor, selected self-pairs and external objects. Read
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

Stop the demos and use a separate unused domain. Run from the workspace with
`NEO_SRC` set as in the build step.

```bash
cd "$HOME/neo_ws"
colcon test --base-paths "$NEO_SRC" --packages-select neo_controller \
  --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
```

The [launch tests](../ros/test) inspect the actual messages for both loops.
They also interrupt streams, send malformed data and confirm recovery.
Each test writes its ROS logs under `build/neo_controller/ros-tests/<test>/log/`
in the workspace. This also supports headless runners without a home directory.
The [validation guide](validation.md) lists the acceptance thresholds.
