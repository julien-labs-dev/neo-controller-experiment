# ROS 2 on Windows with WSL 2

[Overview](../README.md) · [ROS topics and launches](ros2.md) · [Validation](validation.md)

The controller, ROS 2 and RViz run on Ubuntu 24.04. Windows displays the
RViz window through [WSLg](https://learn.microsoft.com/windows/wsl/tutorials/gui-apps).
In PowerShell, check that `wsl -l -v` lists Ubuntu-24.04 with version 2.
For a new installation, follow [Microsoft's WSL guide](https://learn.microsoft.com/windows/wsl/install)
and install Ubuntu 24.04. Open Ubuntu as a regular Linux user.

## Set up the workspace

Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
with the ROS base and development tools. In Ubuntu, keep the workspace under
the Linux home directory. A checkout under `/mnt/c` slows down builds.

```bash
sudo apt update
sudo apt install git ros-jazzy-rviz2 ros-jazzy-rviz-default-plugins ros-jazzy-ros2controlcli
mkdir -p ~/neo_ws/src
git clone https://github.com/julien-labs-dev/neo-controller-experiment.git ~/neo_ws/src/neo_controller
cd ~/neo_ws/src/neo_controller
```

Follow [Build the package](ros2.md#build-the-package) once, then use the
following commands in any new Ubuntu terminal.

```bash
cd ~/neo_ws/src/neo_controller
source ~/neo_ws/install/setup.bash
python3 tools/view.py mock
```

The Panda uses simulated joint hardware. Close RViz before starting another
reach. Try `python3 tools/view.py demo --model axis09` for the nine-axis model.
If the graphics driver fails, try `LIBGL_ALWAYS_SOFTWARE=1 python3 tools/view.py mock`.
The [headless examples](ros2.md) also work without a display.
