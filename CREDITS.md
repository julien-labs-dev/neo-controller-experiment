# Credits and sources

## Project and AI disclosure

**Julien Passama** · Project direction, original [robotics portfolio](https://julienpassama.com/en/)
and the [interactive 6D planning experiment](https://julienpassama.com/en/planning.html)
that this repository builds on.

**This project was developed with AI assistance.** [OpenAI Codex](https://openai.com/codex/)
contributed to the C++ implementation, ROS 2 integration, tests, CI/CD
configuration, visualizations and English documentation. The repository
includes reproducible numerical checks and simulation tests. AI-assisted
work can contain errors. Review the assumptions and validate the software
independently before adapting it to another system.

The NEO algorithm is the work of Jesse Haviland and Peter Corke. This
repository is an independent implementation for simulation. It has no
affiliation with the paper's authors, their institutions or the robot
manufacturers.

## Research

- **Jesse Haviland and Peter Corke, 2021.** [NEO, IEEE Robotics and Automation Letters](https://doi.org/10.1109/LRA.2021.3056060).
  The [open manuscript, equations 19–29](https://arxiv.org/pdf/2010.08686#page=5)
  and [authors' project page](https://jhavl.github.io/neo/) describe the
  reactive motion optimization problem. This port uses a reduced QP,
  simulation-specific gains, finite-difference gradients and additional
  distance checks.
- **Tsuneo Yoshikawa, 1985.** [Manipulability of Robotic Mechanisms](https://doi.org/10.1177/027836498500400201).
  The secondary objective uses the full six-row Jacobian.
- **Donald Goldfarb and Ashok Idnani, 1983.**
  [A numerically stable dual method for solving strictly convex quadratic programs](https://doi.org/10.1007/BF02591962).
  This is the algorithmic reference for the dual active-set method. The
  implementation here solves small active Schur systems with Eigen.
- **Kevin M. Lynch and Frank C. Park, 2017.** [Modern Robotics](https://modernrobotics.northwestern.edu/).
  Chapters 4–6 provide background on kinematics, Jacobians and numerical
  inverse kinematics. This project's geometric Jacobian orders linear
  components before angular components.

## Source of the simulator fixtures

The original [planner documentation](https://julienpassama.com/en/documentation/planification.html)
and [source notes](https://julienpassama.com/en/sources.html) describe the
browser experiment. The optional exporter uses the following scripts from
Julien's portfolio in this order.

1. [Analysis and matrix operations](https://julienpassama.com/assets/js/bras/analysis.js)
2. [Mechanical limits and model references](https://julienpassama.com/assets/js/bras/mechanics.js)
3. [Arm geometry and kinematics](https://julienpassama.com/assets/js/bras/robots.js)
4. [Planning utilities](https://julienpassama.com/assets/js/planification/planning.js)
5. [Scene geometry and collision distances](https://julienpassama.com/assets/js/planification/motion.js)
6. [NEO control law and QP solver](https://julienpassama.com/assets/js/planification/neo.js)

`tests/data/simulator.sha256` identifies the concatenated source revision
after line-ending normalization. `tests/data/simulator.csv` contains 32
numerical reference states. Neither the browser application nor its graphics
libraries are required to run the tests. The GIF and clearance plot in this
repository are generated from the C++ simulation. The three RViz screenshots
show this simulation with the ROS models credited below. No physical-robot logs
are used.

## Robot data

| Preset | Source and adaptation |
| --- | --- |
| Franka Emika Panda | Franka Robotics [arm frames](https://github.com/frankarobotics/franka_ros/blob/develop/franka_description/robots/common/franka_arm.xacro) and [Panda joint limits](https://github.com/frankarobotics/franka_ros/blob/develop/franka_description/robots/panda/joint_limits.yaml). The control model ends at the flange |
| Universal Robots UR5e | [DH table](https://www.universal-robots.com/developer/hardware-and-motion/robot-motion-dh-parameters/) and [UR5e manual](https://www.universal-robots.com/manuals/EN/PDF/SW5_26/user-manual-UR5e-PDF_online/710-965-00_UR5e_User_Manual_en_Global.pdf#page=15). The elbow range mirrors the portfolio preset |
| KUKA LBR iiwa 14 R820 | Haydar Karhan and Zafer Bingül, [Machines 13(10), 944, Table 8](https://www.mdpi.com/2075-1702/13/10/944), converted to standard DH. The preset adds a 126 mm terminal offset and uses [joint ratings from the KUKA manual, p. 22](https://res.cloudinary.com/reshape-prod/image/upload/v1706642086/products/documents/dq4j02zplk582s3qcemj.pdf#page=22) |
| Axis 09 | Original [nine-axis simulation model](https://julienpassama.com/en/sources.html#axis09) from Julien Passama's portfolio |

The capsule radii, exclusion rules, collision margins, gains, start and goal
postures and obstacle trajectories are simulation design choices. They are
unsuitable as calibration or safety data for a physical arm.

## ROS descriptions

The [description adapter](https://github.com/julien-labs-dev/neo-controller-experiment/blob/main/ros/neo_description.py) reads the following ROS
packages at launch. Their meshes and URDFs are not bundled with this release.

| Model | Jazzy package tested | Upstream license information |
| --- | --- | --- |
| Panda | [moveit_resources_panda_description](https://github.com/moveit/moveit_resources/tree/ros2/panda_description) 3.1.0 | BSD package. The MoveIt README credits Franka and identifies the imported files as Apache-2.0 |
| UR5e | [ur_description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/jazzy) 3.6.1 | BSD-3-Clause for the UR5e. See the upstream exceptions for other models |
| LBR iiwa 14 R820 | [kuka_lbr_iiwa_support](https://index.ros.org/p/kuka_lbr_iiwa_support/) 2.0.2 | Apache-2.0, [KUKA robot descriptions](https://github.com/kroshu/kuka_robot_descriptions) |

## Libraries and tooling

The project's MIT license covers the original material in this repository.
External packages, papers and manufacturer documents retain their own
licenses. The build obtains dependencies separately.

- [Eigen](https://gitlab.com/libeigen/eigen) supplies linear algebra. See
  the [Eigen 3.4 licensing notes](https://gitlab.com/libeigen/eigen/-/blob/3.4.0/COPYING.README)
  for MPL 2.0 and per-file exceptions.
- The [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/) package uses
  [rclcpp](https://github.com/ros2/rclcpp), [rclpy](https://github.com/ros2/rclpy),
  [common interfaces](https://github.com/ros2/common_interfaces),
  [launch testing](https://github.com/ros2/launch) and
  [RViz](https://github.com/ros2/rviz). The package manifest lists the
  direct build, runtime and test dependencies.
- [ros2_control](https://control.ros.org/jazzy/) provides
  [mock hardware](https://control.ros.org/jazzy/doc/ros2_control/hardware_interface/doc/mock_components_userdoc.html)
  and the controller manager. [ros2_controllers](https://github.com/ros-controls/ros2_controllers)
  provides the [velocity controller](https://control.ros.org/jazzy/doc/ros2_controllers/velocity_controllers/doc/userdoc.html)
  and joint state broadcaster. Their Jazzy package manifests specify Apache 2.0.
  [robot_state_publisher](https://github.com/ros/robot_state_publisher)
  and [Xacro](https://github.com/ros/xacro) declare BSD licenses.
- [CMake](https://cmake.org/), [colcon](https://colcon.readthedocs.io/),
  [Doxygen](https://www.doxygen.nl/), [GitHub Actions](https://docs.github.com/actions)
  and the [ROS base image](https://github.com/osrf/docker_images/tree/master/ros/jazzy/ubuntu/noble/ros-base) support builds,
  documentation and delivery. [RViz](https://github.com/ros2/rviz) renders the live scene.
- The optional figures use [Matplotlib](https://matplotlib.org/),
  [NumPy](https://numpy.org/), [Pillow](https://python-pillow.org/) and
  [DejaVu Sans](https://dejavu-fonts.github.io/). The GitHub release assets
  contain rendered images without font files.

## Citation

Use `CITATION.cff` to cite this software. When writing about NEO itself,
cite Haviland and Corke's paper as the primary research contribution.
