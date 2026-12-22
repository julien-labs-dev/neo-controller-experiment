# NEO Controller Experiment

[![Build and test](https://github.com/julien-labs-dev/neo-controller-experiment/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/julien-labs-dev/neo-controller-experiment/actions/workflows/ci.yml)
[NEO by Jesse Haviland and Peter Corke](https://jhavl.github.io/neo/) · [Control law](docs/control.md) · [ROS 2 interfaces](docs/ros2.md) · [Releases](https://github.com/julien-labs-dev/neo-controller-experiment/releases)

How closely can a robot arm follow a moving target when four obstacles
cross its path? Both this C++17 implementation and the interactive demo
are based on [Jesse Haviland and Peter Corke’s NEO controller](https://doi.org/10.1109/LRA.2021.3056060).
Every 10 ms it solves a quadratic program for joint velocities, balancing
6D pose tracking and manipulability while limiting the approach speed
near obstacles and joint limits.

| Franka Panda | Universal Robots UR5e | KUKA LBR iiwa 14 |
| :---: | :---: | :---: |
| ![Panda in RViz](docs/panda.png) | ![UR5e in RViz](docs/ur5e.png) | ![iiwa 14 in RViz](docs/iiwa14.png) |

## Run with ROS 2 Jazzy

Start in a colcon workspace with Jazzy sourced on Ubuntu 24.04 (native or WSL 2).

```bash
git clone https://github.com/julien-labs-dev/neo-controller-experiment.git src/neo_controller
rosdep install --from-paths src/neo_controller --ignore-src -y
colcon build --packages-select neo_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=76
ros2 run neo_controller view mock
```

NEO sends joint velocities through `ros2_control` to a simulated Panda.
Close RViz to stop the run. To try the joint integrator, launch one arm at a time.

```bash
ros2 run neo_controller view demo --model panda
ros2 run neo_controller view demo --model ur5e
ros2 run neo_controller view demo --model iiwa14
```

Each sphere follows the curve of its colour. Green shows the requested
flange path and the arrow marks the target x-axis. Toggle **Paths** to hide
the curves or **NEO → Namespaces → Capsules** to inspect the collision
model. Add `--fixed` for the separate fixed-target test.
[Headless launches and TF conventions](docs/ros2.md)

## Reproduce the experiment

Over one 10 s Panda cycle, the smallest sampled gap between the arm and
a sphere was **26.7 mm**. With the same target and no obstacle input it
was **-71.7 mm**, meaning the collision volumes overlapped. Avoidance
can pull the arm away from the target. The [reference results](docs/validation.md#reference-run)
report tracking error and minimum distances for all four numerical models.

Run from the repository root with Eigen 3.4+, CMake 3.22+, Ninja and Python 3.10+.

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DNEO_WITH_ROS2=OFF
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
./build/examples/neo_demo --robot panda --compare --geometry --csv build/panda.csv
python3 tools/check_trace.py build/panda.csv
```

The [test suite](docs/validation.md) checks the solver, 32 reference states
from the browser simulator and the closed loop. The [ROS tests](docs/ros2.md#run-the-integration-tests)
check fault recovery, moving obstacles and convergence to fixed poses in TF.
[Minimal C++ example](examples/consumer/main.cpp) · [Build and CI](CONTRIBUTING.md)

**Simulation only.** Collision checks use capsules and exclude the Panda
fingers. This project provides no hardware safety or hard real-time guarantees. [Model limits](docs/control.md#limits)

Julien Passama maintains this independent implementation. **OpenAI Codex**
assisted with development, tests, CI and documentation.
[Credits and model sources](CREDITS.md) · [Citation](CITATION.cff) · [MIT license](LICENSE)
