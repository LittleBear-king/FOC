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
    (Join-Path $PSScriptRoot "test_foc.c"),
    (Join-Path $repoRoot "App\Common\Src\common_math.c"),
    (Join-Path $repoRoot "App\Common\Src\common_pi.c"),
    (Join-Path $repoRoot "App\FOC\Math\Src\foc_math.c"),
    (Join-Path $repoRoot "App\FOC\Control\Src\foc_modulation.c"),
    (Join-Path $repoRoot "App\FOC\CurrentSense\Src\foc_current_sense.c"),
    (Join-Path $repoRoot "App\FOC\Safety\Src\foc_safety.c")
)

$includes = @(
    ("-I" + (Join-Path $repoRoot "App\Common\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Math\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Control\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\CurrentSense\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Safety\Inc"))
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
