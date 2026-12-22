# SPDX-License-Identifier: MIT
# Run in a dedicated Pixi workspace from an x64 Developer PowerShell.
[CmdletBinding()]
param(
    [ValidateSet('Test', 'Demo', 'Mock')][string]$Mode = 'Test',
    [switch]$UseLocalRuntime
)
$ErrorActionPreference = 'Stop'
$source = (Resolve-Path -LiteralPath "$PSScriptRoot/../..").Path
$work = (Get-Location).Path
$prefix = (Resolve-Path -LiteralPath "$work/.pixi/envs/default").Path
if (!$env:CONDA_PREFIX -or (Resolve-Path -LiteralPath $env:CONDA_PREFIX).Path -ne $prefix) {
    throw 'Run this script with pixi run in the directory containing the copied pixi.toml.'
}
if (!(Get-Command cl.exe -ErrorAction SilentlyContinue) -or $env:VSCMD_ARG_TGT_ARCH -ne 'x64') {
    throw 'Start an x64 Developer PowerShell for Visual Studio 2022 first.'
}
$env:CMAKE_PREFIX_PATH = "$prefix\Library"
$env:CMAKE_GENERATOR = 'Ninja'
$env:CMAKE_BUILD_PARALLEL_LEVEL = '2'
$env:ROS_HOME = "$work\roshome"
$env:ROS_LOG_DIR = "$work\roslogs"
$env:ROS_AUTOMATIC_DISCOVERY_RANGE = 'LOCALHOST'
if (!$env:ROS_DOMAIN_ID) { $env:ROS_DOMAIN_ID = '76' }
$env:RMW_IMPLEMENTATION = 'rmw_fastrtps_cpp'
$env:PYTHONUTF8 = '1'
$env:PYTHONNOUSERSITE = '1'
$env:PATH = "$prefix\Library\bin;$prefix;$prefix\Scripts;$env:PATH"

function Install-NeoLocalRuntime {
    # Optional workaround for a conflicting system VCRUNTIME140 in this process family.
    $dll = Join-Path $prefix 'vcruntime140.dll'
    $signature = Get-AuthenticodeSignature -FilePath $dll
    if ((Get-Item -LiteralPath $dll).VersionInfo.ProductVersion -notlike '14.44.*' -or
        $signature.Status -ne 'Valid' -or
        $signature.SignerCertificate.Subject -notlike '*Microsoft Corporation*') {
        throw 'Expected a Microsoft-signed MSVC 14.44 runtime from this Pixi environment.'
    }
    $expected = (Get-FileHash -LiteralPath $dll).Hash
    foreach ($folder in @("$work\ros_ws\install\lib\neo_controller",
                           "$prefix\Library\lib\controller_manager",
                           "$prefix\Library\lib\robot_state_publisher")) {
        $target = Join-Path $folder 'vcruntime140.dll'
        if (!(Test-Path -LiteralPath $target)) {
            [System.IO.File]::Copy($dll, $target, $false)
        }
        if ((Get-FileHash -LiteralPath $target).Hash -ne $expected) {
            throw "A different application runtime already exists in $folder."
        }
    }
}

New-Item -ItemType Directory -Force -Path "$work\ros_ws" | Out-Null
Set-Location -LiteralPath "$work\ros_ws"
if ($Mode -eq 'Test') {
    colcon build --base-paths "$source" --merge-install --packages-select neo_controller `
        --cmake-args -DNEO_WITH_ROS2=ON -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
    if ($LASTEXITCODE) { throw 'colcon build failed' }
}
if (!(Test-Path -LiteralPath 'install/local_setup.ps1')) {
    throw 'Build the package once with -Mode Test before running a demo.'
}
if ($UseLocalRuntime) { Install-NeoLocalRuntime }
. .\install\local_setup.ps1
if ($Mode -eq 'Test') {
    ros2 interface show neo_controller/msg/Scene
    if ($LASTEXITCODE) { throw 'Scene interface is missing' }
    colcon test --base-paths "$source" --merge-install --packages-select neo_controller `
        --return-code-on-test-failure --event-handlers console_direct+ --ctest-args --output-on-failure
    $testResult = $LASTEXITCODE
    colcon test-result --verbose
    if ($testResult -or $LASTEXITCODE) { throw 'ROS test failure' }
} else {
    $launcher = $Mode.ToLowerInvariant() + '.launch.py'
    ros2 launch neo_controller $launcher
    if ($LASTEXITCODE) { throw "Launch failed for $launcher" }
}
