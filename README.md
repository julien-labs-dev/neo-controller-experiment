# NEO Controller Experiment

[![Build and test](https://github.com/julien-labs-dev/neo-controller-experiment/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/julien-labs-dev/neo-controller-experiment/actions/workflows/ci.yml)
[Interactive planner](https://julienpassama.com/en/planning.html) · [Control law](docs/control.md) · [ROS 2 interfaces](docs/ros2.md) · [Releases](https://github.com/julien-labs-dev/neo-controller-experiment/releases)

A moving obstacle crosses a robot arm’s path halfway through a reach. Can the
arm still reach the target without hitting it? This C++17 implementation of
[Haviland and Corke’s NEO controller](https://doi.org/10.1109/LRA.2021.3056060)
solves a quadratic program at each step. It balances 6D tracking and
manipulability while limiting the approach speed near obstacles and joint limits.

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

Orange spheres are obstacles. The green arrow marks the target x-axis.
Enable **NEO → Namespaces → Capsules** to see the shapes used for distance
checks. See the [headless launches and TF conventions](docs/ros2.md) for details.

## Reproduce the experiment

In the same Panda scene, the closest sampled gap was **48.9 mm** with obstacle
feedback and **−17.1 mm** without it. A negative gap means the collision shapes
overlapped. [Compare the two runs](docs/reach.gif) · [Clearance plot](docs/clearance.png)

Run the comparison from the repository root with Eigen 3.4+, CMake 3.22+ and Ninja.

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DNEO_WITH_ROS2=OFF
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
./build/examples/neo_demo --robot panda --compare --geometry --csv build/panda.csv
python3 tools/check_trace.py build/panda.csv
```

The [test suite](docs/validation.md) checks the solver, 32 reference states
from the browser simulator and the closed loop. The [ROS tests](docs/ros2.md#run-the-integration-tests)
check invalid feedback and compare each robot’s TF pose with its target.
[Minimal C++ example](examples/consumer/main.cpp) · [Build and CI](CONTRIBUTING.md)

**Simulation only.** Collision checks use capsules and exclude the Panda
fingers. This project provides no hardware safety or hard real-time guarantees. [Model limits](docs/control.md#limits)

Developed by [Julien Passama](https://julienpassama.com/en/) with assistance
from **OpenAI Codex** for implementation, tests, CI and documentation.
[Credits and model sources](CREDITS.md) · [Citation](CITATION.cff) · [MIT license](LICENSE)
