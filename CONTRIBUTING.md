# Development and releases

## Repository map

| Location | Responsibility |
| --- | --- |
| [`include/neo`](include/neo) | Public model, controller, result and diagnostics types |
| [`src`](src) | Kinematics, four simulation presets, distances, QP construction and active-set solver |
| [`examples`](examples) | Shared scenario, headless comparison tool and installed-library consumer |
| [`tests`](tests) | Standalone numerical checks and recorded simulator samples |
| [`ros`](ros), [`msg`](msg) | ROS node, input checks, scenario publisher, visualization, generated messages and launch tests |
| [`launch`](launch), [`config`](config), [`urdf`](urdf) | Demo and mock launches, controller parameters, RViz settings and simulated Panda |
| [`tools`](tools) | Reference export, trace validation, RViz startup and release packaging |

Keep the core independent of ROS. A new constraint should have a physical
interpretation, units, a binding case and a rejection case. When changing a
robot preset, check the relevant limits and DH frames, the default scenario
and any corresponding Xacro. Explain intentional changes to the reference
trajectory. Avoid refreshing regression data solely to satisfy a failing test.

## Local checks

Start with the [release build](README.md#reproduce-the-experiment). For a
second build on Ubuntu, use Clang with AddressSanitizer, UndefinedBehaviorSanitizer
and Eigen's runtime allocation guard. Install `clang` and `libclang-rt-dev` if
needed.

```bash
cmake -S . -B build/check -G Ninja -DCMAKE_CXX_COMPILER=clang++ \
  -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS_DEBUG="-O1 -g1" \
  -DNEO_WITH_ROS2=OFF -DNEO_WARNINGS_AS_ERRORS=ON \
  -DNEO_SANITIZERS=ON -DNEO_CHECK_ALLOCATIONS=ON
cmake --build build/check --parallel 2
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
  ctest --test-dir build/check --output-on-failure
```

The allocation guard uses Eigen assertions while the four closed-loop tests
call `step`. Keep assertions enabled. It checks Eigen heap use in that code
path. It does not instrument the whole process, ROS or the standard library.

Check that a downstream build can consume the installed CMake package.

```bash
cmake --install build --prefix "$PWD/build/prefix"
cmake -S examples/consumer -B build/consumer -DCMAKE_PREFIX_PATH="$PWD/build/prefix"
cmake --build build/consumer
ctest --test-dir build/consumer --output-on-failure
```

To build the library only, set `BUILD_TESTING=OFF`, `NEO_BUILD_DEMO=OFF` and
`NEO_WITH_ROS2=OFF`. A sourced ROS 2 environment enables the ROS package by
default. Set `NEO_WITH_ROS2` explicitly when switching workspaces. Use a
fresh build directory when changing compiler, generator or Eigen major version.

Run the [ROS tests](docs/ros2.md#run-the-integration-tests) when changing
the control loop or a ROS interface. Keep demonstrations out of the test
domain.

## Style and API reference

Use C++17 and the checked-in [clang-format rules](.clang-format). The C++
sources were formatted with clang-format 19. Write documentation and
diagnostic text in English. Describe frames and units at each interface.

```bash
git ls-files -z '*.cpp' '*.hpp' | xargs -0 clang-format --dry-run --Werror
git diff --check
doxygen docs/Doxyfile
```

The generated API starts at `build/api/index.html`. Generated files stay out
of version control. The [validation notes](docs/validation.md) cover the
reference data, trace format and distance checks.

## GitHub Actions

The [workflow](.github/workflows/ci.yml) runs for pull requests, pushes to
`main`, version tags and manual dispatches. The Linux matrix uses GCC in
Release and Clang with sanitizers in Debug.
The ROS job resolves dependencies from `package.xml` and exercises the
installed launch files on Ubuntu 24.04 with ROS 2 Jazzy.

Build and test jobs have read-only repository access. The GCC job installs
the library, tests the consumer and uploads a short-lived release bundle.
Only a version-tag push can run the draft-release job, which depends on all
test jobs. That job uses the built-in GitHub token with permission to write
repository contents. It does not execute the packaged sources.

## Prepare a release

Update the version in [CMakeLists.txt](CMakeLists.txt),
[package.xml](package.xml) and [CITATION.cff](CITATION.cff) together.
Keep the [credits](CREDITS.md) and AI disclosure current.
Run the tests on the intended commit
and start from a clean checkout. Use Python 3.10+, Git and Doxygen.
The tag must match all three version declarations. The output directory must be
new.

```bash
python3 tools/release.py --tag v0.1.0 --demo build/examples/neo_demo --out dist
(cd dist && sha256sum --check SHA256SUMS)
```

The [packager](tools/release.py) exports `HEAD`, builds the API reference
from tracked headers and Markdown in an isolated directory and verifies a fresh Panda
trace. It also checks the published distances and the four rows of the
[reference table](docs/validation.md#reference-run) against new runs. The archive with the `-docs` suffix contains the same tree with
`build/api/index.html` added. The other files are `panda.csv` with geometry and
`SHA256SUMS`. No binary, ROS installation or system runtime is distributed.

For a hosted release, push a matching annotated tag such as `v0.1.0` to
the intended repository after review. The workflow verifies the checksums
again and attaches the four files to a **draft** GitHub Release. Review the
generated notes and assets before making the release public. No package is
published to a registry.
