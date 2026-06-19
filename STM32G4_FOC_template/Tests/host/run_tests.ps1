$ErrorActionPreference = "Stop"

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$buildDir = Join-Path $repoRoot ".codex-build\host-tests"
$compiler = "C:\Program Files\Webots\msys64\mingw64\bin\gcc.exe"
$runtimeDir = "C:\Program Files\Git\mingw64\bin"

if (-not (Test-Path -LiteralPath $compiler)) {
    throw "Host compiler not found: $compiler"
}

New-Item -ItemType Directory -Force -Path $buildDir | Out-Null
$env:PATH = "C:\Program Files\Webots\msys64\mingw64\bin;$runtimeDir;$env:PATH"

$sources = @(
    (Join-Path $PSScriptRoot "test_main.c"),
    (Join-Path $PSScriptRoot "test_math.c"),
    (Join-Path $PSScriptRoot "test_pi.c"),
    (Join-Path $PSScriptRoot "test_modulation.c"),
    (Join-Path $PSScriptRoot "test_current_sense.c"),
    (Join-Path $PSScriptRoot "test_identification.c"),
    (Join-Path $PSScriptRoot "test_startup.c"),
    (Join-Path $PSScriptRoot "test_safety.c"),
    (Join-Path $PSScriptRoot "test_filter.c"),
    (Join-Path $PSScriptRoot "test_perf.c"),
    (Join-Path $PSScriptRoot "test_trajectory.c"),
    (Join-Path $PSScriptRoot "test_torque.c"),
    (Join-Path $PSScriptRoot "test_observer_stub.c"),
    (Join-Path $PSScriptRoot "test_encoder.c"),
    (Join-Path $PSScriptRoot "test_hall.c"),
    (Join-Path $PSScriptRoot "test_flash_params.c"),
    (Join-Path $PSScriptRoot "test_observer_smo.c"),
    (Join-Path $PSScriptRoot "test_observer_hfi.c"),
    (Join-Path $PSScriptRoot "test_canopen.c"),
    (Join-Path $PSScriptRoot "..\unity\unity.c"),
    (Join-Path $repoRoot "App\Common\Src\common_math.c"),
    (Join-Path $repoRoot "App\Common\Src\common_pi.c"),
    (Join-Path $repoRoot "App\Common\Src\common_filter.c"),
    (Join-Path $repoRoot "App\Common\Src\common_ramp.c"),
    (Join-Path $repoRoot "App\Common\Src\common_crc.c"),
    (Join-Path $repoRoot "App\Common\Src\common_perf.c"),
    (Join-Path $repoRoot "App\FOC\Angle\Src\foc_angle.c"),
    (Join-Path $repoRoot "App\FOC\Math\Src\foc_math.c"),
    (Join-Path $repoRoot "App\FOC\Control\Src\foc_control.c"),
    (Join-Path $repoRoot "App\FOC\Control\Src\foc_deadtime.c"),
    (Join-Path $repoRoot "App\FOC\Control\Src\foc_modulation.c"),
    (Join-Path $repoRoot "App\FOC\Control\Src\foc_trajectory.c"),
    (Join-Path $repoRoot "App\FOC\Control\Src\foc_torque.c"),
    (Join-Path $repoRoot "App\FOC\Calibration\Src\foc_identification.c"),
    (Join-Path $repoRoot "App\FOC\CurrentSense\Src\foc_current_sense.c"),
    (Join-Path $repoRoot "App\FOC\Safety\Src\foc_safety.c"),
    (Join-Path $repoRoot "App\FOC\Observer\Src\foc_observer.c"),
    (Join-Path $repoRoot "App\FOC\Observer\Src\foc_observer_flux_pll.c"),
    (Join-Path $repoRoot "App\FOC\Observer\Src\foc_observer_smo.c"),
    (Join-Path $repoRoot "App\FOC\Observer\Src\foc_observer_hfi.c"),
    (Join-Path $repoRoot "App\FOC\Startup\Src\foc_startup.c"),
    (Join-Path $repoRoot "App\FOC\Runtime\Src\foc_motor.c"),
    (Join-Path $repoRoot "App\FOC\Sensor\Src\foc_encoder.c"),
    (Join-Path $repoRoot "App\FOC\Sensor\Src\foc_hall.c"),
    (Join-Path $repoRoot "App\FOC\NVM\Src\foc_nvm.c"),
    (Join-Path $repoRoot "App\Protocol\CANopen\Src\co_core.c"),
    (Join-Path $repoRoot "App\FOC\Config\Src\foc_parameters.c")
)

$includes = @(
    ("-I" + (Join-Path $PSScriptRoot "..\unity")),
    "-I$PSScriptRoot",
    ("-I" + (Join-Path $repoRoot "App\Common\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Angle\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Math\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Control\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Calibration\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\CurrentSense\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Safety\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Observer\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Startup\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Sensor\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Config\Inc")),
    ("-I" + (Join-Path $repoRoot "App\Protocol\CANopen\Inc"))
)

$executable = Join-Path $buildDir "test_foc.exe"
$arguments = @(
    "-std=c99",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-pedantic",
    "-O2"
) + $includes + $sources + @("-lm", "-o", $executable)

& $compiler @arguments
if ($LASTEXITCODE -ne 0) {
    throw "Host test compilation failed with exit code $LASTEXITCODE"
}

& $executable
if ($LASTEXITCODE -ne 0) {
    throw "Host tests failed with exit code $LASTEXITCODE"
}
