# Windows builds

[Overview](../README.md) · [ROS 2 lab](ros2.md) · [Validation](validation.md)

Use Windows x64, PowerShell 7, CMake 3.22+ and Visual Studio 2022 with the
Desktop development with C++ workload and the Windows SDK. Keep the checkout
and build paths short to leave room for generated ROS interface names.

## C++ and MSVC

Run from the checkout. The [Eigen installer](../tools/install_eigen.ps1)
downloads the Eigen 3.4.0 source archive, verifies its SHA-256 digest and
installs the headers and CMake files in the chosen private prefix. Skip it
if Eigen 3.4 or newer is already available.

```powershell
$eigen = Join-Path $PWD 'build/eigen'
./tools/install_eigen.ps1 -Prefix $eigen
cmake -S . -B build/msvc -G "Visual Studio 17 2022" -A x64 "-DCMAKE_PREFIX_PATH=$eigen" -DNEO_WITH_ROS2=OFF
cmake --build build/msvc --config Release --parallel 2
ctest --test-dir build/msvc -C Release --output-on-failure
./build/msvc/examples/Release/neo_demo.exe --robot panda --compare --csv build/panda.csv
python tools/check_trace.py build/panda.csv
python tools/replay.py --demo build/msvc/examples/Release/neo_demo.exe --output build/replay.html
Start-Process ./build/replay.html
```

The trace checker and interactive replay use Python 3.10+ with the standard library.
The library, demo and CTest suite work without Python.
With a GCC or Clang toolchain and Ninja, use the single-configuration CMake
commands in the [README](../README.md#reproduce-the-experiment) with a matching
Eigen installation.

## ROS 2 Jazzy with RoboStack

The ROS CI job targets Ubuntu 24.04. This additional recipe runs the launch
tests natively on Windows using [RoboStack](https://robostack.github.io/GettingStarted.html)
and [Pixi](https://pixi.sh/). Use an x64 Developer PowerShell for Visual Studio
2022 with `cl.exe`, `pwsh` and `pixi` on the path. Start without another ROS
distribution or Conda environment loaded. The dedicated workspace will contain
its own packages, build, install and logs. Allow several GB of space.

```powershell
$src = (Get-Location).Path
$work = Join-Path $HOME 'neo-jazzy'
New-Item -ItemType Directory -Path $work
Copy-Item -LiteralPath "$src/tools/windows/pixi.toml" -Destination $work
Set-Location -LiteralPath $work
pixi install
$env:ROS_DOMAIN_ID = '76'
pixi run --locked pwsh -NoProfile -File "$src/tools/windows/jazzy.ps1" -Mode Test
```

Use a new empty directory for the first install. For later runs, return to that
workspace and reuse the generated `pixi.lock`. The [manifest](../tools/windows/pixi.toml)
constrains the main dependencies. A new solve can select different package
builds. The local validation environment used Python 3.14, Eigen 5.0.1,
`controller_manager` 4.50.0, `pal_statistics` 2.8.2 and Fast DDS.

The [script](../tools/windows/jazzy.ps1) runs `colcon build --merge-install`,
loads the local overlay, checks the generated `Scene` interface and runs CTest
through colcon. It limits discovery to localhost. Select an unused ROS domain.
A subsequent launch reuses the installed package.

```powershell
pixi run --locked pwsh -NoProfile -File "$src/tools/windows/jazzy.ps1" -Mode Demo
# After stopping the first launch
pixi run --locked pwsh -NoProfile -File "$src/tools/windows/jazzy.ps1" -Mode Mock
```

### Runtime compatibility

On the validation machine, the system's MSVC 14.52 runtime and this RoboStack
environment exhibited startup failures. If a node exits with `0xC0000005`
during initialization, the tested application-local workaround is available
as an explicit option.

```powershell
pixi run --locked pwsh -NoProfile -File "$src/tools/windows/jazzy.ps1" -Mode Test -UseLocalRuntime
```

The option checks the version and Microsoft signature of the Pixi environment's
`vcruntime140.dll` (14.44). It puts an identical copy beside the locally built
nodes and the environment's `controller_manager` and `robot_state_publisher`
executables. It refuses to overwrite a different DLL. It leaves the system
runtime untouched. Reapply the option after rebuilding the private environment
if needed. The files are for local testing and are excluded from releases.

A warning about the `latest` log symlink can appear if Windows restricts link
creation. The dated log directory remains usable. During teardown Windows
launch testing may escalate from SIGINT to SIGTERM. Check the actual test
results and the timing of any process exit. A node exiting during a test
requires investigation even if the same node worked on an earlier run.
