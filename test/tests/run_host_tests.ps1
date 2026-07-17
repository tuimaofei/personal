param()

$ErrorActionPreference = "Stop"
$Root = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
$RepoRoot = $Root
while (-not (Test-Path -LiteralPath (Join-Path $RepoRoot "YIS\YIS106+stm32f405_imu\MDK-ARM\imu_attitude.c"))) {
    $Parent = Split-Path -Parent $RepoRoot
    if ($Parent -eq $RepoRoot) { throw "cannot locate repository root containing approved IMU algorithm" }
    $RepoRoot = $Parent
}
$Build = Join-Path $env:TEMP "f405-dual-imu-host-tests"
New-Item -ItemType Directory -Force -Path $Build | Out-Null
$Common = @("-std=c99", "-O2", "-Wall", "-Wextra", "-Werror")
$Passed = 0

function Build-And-Run {
    param([string]$Name, [string[]]$Sources, [string[]]$Includes, [switch]$Math)
    $Exe = Join-Path $Build ($Name + ".exe")
    $Args = @($Common)
    foreach ($Include in $Includes) { $Args += @("-I", $Include) }
    $Args += $Sources
    if ($Math) { $Args += "-lm" }
    $Args += @("-o", $Exe)
    & gcc @Args
    if ($LASTEXITCODE -ne 0) { throw "compile failed: $Name" }
    & $Exe
    if ($LASTEXITCODE -ne 0) { throw "test failed: $Name" }
    $script:Passed++
    Write-Output "PASS $Name"
}

$Inc = Join-Path $Root "Core\Inc"
$Src = Join-Path $Root "Core\Src"
$HostTests = Join-Path $Root "tests\host"
$FakeHal = Join-Path $HostTests "fake_hal"

Build-And-Run "dual_attitude" @(
    (Join-Path $HostTests "test_dual_attitude.c"),
    (Join-Path $Src "imu_attitude.c")
) @($Inc) -Math
Build-And-Run "axis_map" @(
    (Join-Path $HostTests "test_axis_map.c"),
    (Join-Path $Src "axis_map.c")
) @($Inc) -Math
Build-And-Run "installation_calibration" @(
    (Join-Path $HostTests "test_installation_calibration.c"),
    (Join-Path $Src "installation_calibration.c")
) @($Inc) -Math
Build-And-Run "imu_lowpass" @(
    (Join-Path $HostTests "test_imu_lowpass.c"),
    (Join-Path $Src "imu_lowpass.c")
) @($Inc)
Build-And-Run "sample_scheduler" @(
    (Join-Path $HostTests "test_sample_scheduler.c"),
    (Join-Path $Src "sample_scheduler.c")
) @($Inc)
Build-And-Run "time_us" @(
    (Join-Path $HostTests "test_time_us.c"),
    (Join-Path $Src "time_us.c")
) @($FakeHal, $Inc)
Build-And-Run "icm45686" @(
    (Join-Path $HostTests "test_icm45686.c"),
    (Join-Path $Src "icm45686.c")
) @($FakeHal, $Inc) -Math
Build-And-Run "icm42688" @(
    (Join-Path $HostTests "test_icm42688.c"),
    (Join-Path $Src "icm42688.c")
) @($FakeHal, $Inc) -Math
Build-And-Run "dual_imu_app" @(
    (Join-Path $HostTests "test_dual_imu_app.c"),
    (Join-Path $Src "dual_imu_app.c"),
    (Join-Path $Src "remote_imu_stream.c"),
    (Join-Path $Src "axis_map.c"),
    (Join-Path $Src "installation_calibration.c"),
    (Join-Path $Src "imu_lowpass.c"),
    (Join-Path $Src "sample_scheduler.c"),
    (Join-Path $Src "imu_attitude.c")
) @($FakeHal, $Inc) -Math
Build-And-Run "dual_imu_telemetry" @(
    (Join-Path $HostTests "test_dual_imu_telemetry.c"),
    (Join-Path $Src "dual_imu_telemetry.c")
) @($FakeHal, $Inc)
Build-And-Run "remote_imu_stream" @(
    (Join-Path $HostTests "test_remote_imu_stream.c"),
    (Join-Path $Src "remote_imu_stream.c")
) @($FakeHal, $Inc) -Math

$RegressionDir = Join-Path $RepoRoot "YIS\tests\imu_attitude"
Get-ChildItem -LiteralPath $RegressionDir -Filter "test_*.c" |
    Sort-Object Name |
    ForEach-Object {
        Build-And-Run $_.BaseName @(
            $_.FullName,
            (Join-Path $Src "imu_attitude.c")
        ) @($Inc) -Math
    }

Write-Output "PASS total=$Passed"
