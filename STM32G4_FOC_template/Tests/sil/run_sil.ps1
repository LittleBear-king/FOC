$ErrorActionPreference = "Stop"

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$buildDir = Join-Path $repoRoot ".codex-build\sil-tests"
$compiler = "C:\Program Files\Webots\msys64\mingw64\bin\gcc.exe"
$runtimeDir = "C:\Program Files\Git\mingw64\bin"

if (-not (Test-Path -LiteralPath $compiler)) {
    throw "Host compiler not found: $compiler"
}

New-Item -ItemType Directory -Force -Path $buildDir | Out-Null
$env:PATH = "C:\Program Files\Webots\msys64\mingw64\bin;$runtimeDir;$env:PATH"

$silSources = @(
    (Join-Path $PSScriptRoot "sil_motor_model.c"),
    (Join-Path $PSScriptRoot "sil_inverter_model.c")
)

$commonSources = @(
    (Join-Path $repoRoot "App\Common\Src\common_math.c"),
    (Join-Path $repoRoot "App\Common\Src\common_pi.c")
)

$includes = @(
    "-I$PSScriptRoot",
    ("-I" + (Join-Path $repoRoot "App\Common\Inc")),
    ("-I" + (Join-Path $repoRoot "App\FOC\Inc"))
)

function Build-And-Run {
    param([string]$Name, [string[]]$ExtraSources)

    $exe = Join-Path $buildDir "$Name.exe"
    $allSources = $ExtraSources + $silSources + $commonSources
    $flags = @("-std=c99", "-Wall", "-Wextra", "-Werror", "-pedantic", "-O2")

    Write-Host "=== $Name ===" -ForegroundColor Cyan
    & $compiler @flags $includes $allSources @("-lm", "-o", $exe)
    if ($LASTEXITCODE -ne 0) {
        Write-Host "  FAIL: compilation error" -ForegroundColor Red
        return $false
    }

    & $exe
    if ($LASTEXITCODE -ne 0) {
        Write-Host "  FAIL: simulation failed" -ForegroundColor Red
        return $false
    }
    Write-Host ""
    return $true
}

$allPassed = $true

# ── current loop ──
$cl = Build-And-Run "sil_current_loop" @((Join-Path $PSScriptRoot "sil_current_loop.c"))
if (-not $cl) { $allPassed = $false }

# ── speed loop ──
$sl = Build-And-Run "sil_speed_loop" @((Join-Path $PSScriptRoot "sil_speed_loop.c"))
if (-not $sl) { $allPassed = $false }

if (-not $allPassed) {
    throw "One or more SIL simulations failed"
}

Write-Host "ALL SIL simulations PASSED" -ForegroundColor Green
