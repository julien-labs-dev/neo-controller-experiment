# SPDX-License-Identifier: MIT
# Install Eigen headers and CMake metadata under a private prefix for Windows CI.
param([Parameter(Mandatory = $true)][string]$Prefix)

$ErrorActionPreference = 'Stop'
$root = Join-Path ([System.IO.Path]::GetFullPath($Prefix)) 'src'
New-Item -ItemType Directory -Force -Path $root | Out-Null
$archive = Join-Path $root 'eigen-3.4.0.tar.gz'
$uri = 'https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz'
Invoke-WebRequest -Uri $uri -OutFile $archive
$sha = '8586084F71F9BDE545EE7FA6D00288B264A2B7AC3607B974E54D13E7162C1C72'
if ((Get-FileHash -LiteralPath $archive -Algorithm SHA256).Hash -ne $sha) {
    throw 'Unexpected Eigen archive digest'
}
tar.exe -xzf $archive -C $root
if ($LASTEXITCODE) { throw 'Eigen extraction failed' }
cmake -S "$root/eigen-3.4.0" -B "$root/build" -DBUILD_TESTING=OFF `
    "-DCMAKE_POLICY_VERSION_MINIMUM=3.5" "-DCMAKE_INSTALL_PREFIX=$Prefix"
if ($LASTEXITCODE) { throw 'Eigen configuration failed' }
cmake --install "$root/build" --config Release
if ($LASTEXITCODE) { throw 'Eigen installation failed' }
