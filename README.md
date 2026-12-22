# NEO Controller

[![Build and test](https://github.com/julien-labs-dev/neo-controller-experiment/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/julien-labs-dev/neo-controller-experiment/actions/workflows/ci.yml)
[Interactive planner](https://julienpassama.com/en/planning.html) · [Releases](https://github.com/julien-labs-dev/neo-controller-experiment/releases) · [Report an issue](https://github.com/julien-labs-dev/neo-controller-experiment/issues)

**Reactive motion control for 6–9 axis robot arms in C++17 and ROS 2.**

What happens when a moving obstacle crosses a robot's path halfway through a reach?
At each control step, NEO chooses joint velocities that track a 6D flange pose,
favour dexterous configurations and limit how fast the arm can approach nearby
objects. When those objectives conflict, the controller can give up some tracking
accuracy to make room for the obstacle.

This library grew out of Julien Passama's [interactive 6D planner](https://julienpassama.com/en/planning.html).
The control law follows [Jesse Haviland and Peter Corke's NEO paper](https://arxiv.org/abs/2010.08686).
The C++ core depends only on Eigen. An optional ROS 2 Jazzy package connects it
to a velocity controller through DDS.

> [!NOTE]
> **AI disclosure** — This project was developed with the assistance of OpenAI Codex,
> including the C++ port, ROS 2 integration, tests, CI/CD and documentation.
> Review the implementation and validate it independently before adapting it.
> See [credits and sources](CREDITS.md) for attribution and provenance.

[Control law](docs/control.md) · [ROS 2 demos](docs/ros2.md) · [Validation](docs/validation.md) · [WSL 2](docs/wsl.md) · [Development and releases](CONTRIBUTING.md)

## A moving obstacle, two runs

The same simulated Panda reaches for the same goal twice. Only one run supplies
the controller with the two sphere observations. Both runs keep the joint,
self-collision and floor constraints.

![Panda moving towards the crosshair. NEO bends the path around the moving sphere while the comparison arm overlaps it.](docs/reach.gif)

The animation replays the first two simulated seconds, slowing down the
closest approach. The crosshair marks the flange goal. The sphere turns red
when the models overlap. [View the clearance plot](docs/clearance.png).

Across 500 samples at 100 Hz, the smallest gap to an external sphere was **48.9 mm**
with observations and **−17.1 mm** without them. An obstacle constraint was active
on 46 ticks. A negative gap means that the collision shapes overlap. These are
[reproducible simulation results](docs/validation.md) for one scene.

## Reproduce the experiment

Use CMake 3.22+ and Eigen 3.4+. Run the following from the repository root on Ubuntu 24.04.

```bash
sudo apt install build-essential cmake ninja-build libeigen3-dev python3
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DNEO_WITH_ROS2=OFF
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
./build/examples/neo_demo --robot panda --compare --csv build/panda.csv
python3 tools/check_trace.py build/panda.csv
```

Try `--robot ur5e`, `--robot iiwa14` or `--robot axis09` for the other arms.
The demo advances a fixed simulation clock. It prints position and orientation
error, sampled clearance, optimality residuals and measured step times.
The Python check uses the standard library and expects the default Panda comparison.
Add `--geometry` to export the collision shapes and [rebuild the animation](docs/validation.md#rebuild-the-figures).

### Interactive replay

Download [replay.html](https://github.com/julien-labs-dev/neo-controller-experiment/releases/download/v0.1.0/replay.html) or use Python 3.10+ and the built demo to generate it.
Open `build/replay.html` in a browser to orbit the arm, zoom, switch models,
inspect each joint velocity, or jump to the minimum baseline gap with **Closest pass**.
The viewer replays C++ results. It has no connection to ROS or physical equipment.

```bash
python3 tools/replay.py --demo build/examples/neo_demo --output build/replay.html
```

## Use the library

A step consumes the measured joint angles, a goal, a time horizon and an
optional scene of up to eight moving spheres. It returns a command in rad/s
and the solver diagnostics. The caller owns the state and the integration loop.

```cpp
#include <neo/controller.hpp>
#include <iostream>

int main() {
  const neo::Controller controller(neo::make_model("panda"));
  const auto q = controller.model().home();
  auto goal = controller.model().evaluate(q).tool;
  goal.position.y() += 0.05;  // 5 cm in the base frame

  const auto step = controller.step(q, goal, 0.01);
  if (!step) {
    std::cerr << neo::to_string(step.status) << '\n';
    return 1;
  }
  std::cout << step.velocity.transpose() << '\n';
}
```

Install with `cmake --install build --prefix "$PWD/build/prefix"`.
The [standalone consumer](examples/consumer) uses
`find_package(neo_controller CONFIG REQUIRED)` and links to `neo::core`.
The public API is in [controller.hpp](include/neo/controller.hpp) and
[model.hpp](include/neo/model.hpp).

## Run with ROS 2 Jazzy

Clone the repository with `git clone https://github.com/julien-labs-dev/neo-controller-experiment.git`.
After [building the workspace](docs/ros2.md#build-the-package), run
`python3 tools/view.py mock` from the repository root for a live RViz view.
For headless use, choose one of the two launch files.

```bash
# Lightweight joint integrator, all four arm presets
ros2 launch neo_controller demo.launch.py model:=axis09

# Separate run with a Panda, controller_manager and simulated hardware
ros2 launch neo_controller mock.launch.py
```

The second launch sends real ROS messages to a
`velocity_controllers/JointGroupVelocityController` backed by
`mock_components/GenericSystem`. The package publishes RViz markers, measured
tracking errors and solver health. The [ROS 2 guide](docs/ros2.md) includes
topic names, units, timing rules and failure cases.

## What is tested

- 32 states replayed from the JavaScript simulator, including 19 with active constraints.
- 800 independent QP checks, finite-difference Jacobian tests and four closed-loop reaches.
- Invalid inputs, joint limits, moving obstacles, self-contact and sampled collisions between ticks.
- Three ROS launch tests covering bad or missing DDS data, recovery and both feedback loops.

[GitHub Actions](.github/workflows/ci.yml) builds on Ubuntu 24.04, runs
sanitizers and the Jazzy integration tests, and prepares a **draft** release for a
matching version tag. [Build the API reference and release assets locally](CONTRIBUTING.md).

## Scope

This is a kinematic simulation and research project. Capsule geometry, sampled
clearances and linear obstacle prediction have limits. A local controller can
stall, and a zero velocity request cannot stop an approaching object. The project
does not model braking, torque, payload or communication loss at a physical drive.
Use the isolated demos for evaluation. See [assumptions and limits](docs/control.md#limits).

## Credits and citation

See [credits and sources](CREDITS.md) for the papers, simulator code, robot
data and dependencies. Use [CITATION.cff](CITATION.cff) for this software and
cite [Haviland and Corke](https://doi.org/10.1109/LRA.2021.3056060) for the NEO algorithm.

[MIT license](LICENSE) · Julien Passama
