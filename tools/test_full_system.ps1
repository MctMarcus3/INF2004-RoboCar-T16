param(
    [string]$PicoSdkPath = "$env:USERPROFILE\.pico-sdk\sdk\2.3.1",
    [string]$MsysRoot = 'C:\msys64',
    [string]$PythonPath = '',
    [int]$Jobs = 4
)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
if (-not $PythonPath) {
    $guiPython = Join-Path $projectRoot 'telemetry_gui\.venv\Scripts\python.exe'
    if (Test-Path -LiteralPath $guiPython) {
        $PythonPath = (Resolve-Path -LiteralPath $guiPython).Path
    } else {
        $PythonPath = (Get-Command python -ErrorAction Stop).Source
    }
}
$makeExecutable = Join-Path $MsysRoot 'ucrt64\bin\mingw32-make.exe'
$gccExecutable = Join-Path $MsysRoot 'ucrt64\bin\gcc.exe'
foreach ($dependency in @($PythonPath, $makeExecutable, $gccExecutable,
    (Join-Path $PicoSdkPath 'lib\lwip\src\apps\mqtt\mqtt.c'))) {
    if (-not (Test-Path -LiteralPath $dependency)) { throw "Missing test dependency: $dependency" }
}
Push-Location -LiteralPath $projectRoot
$testPreviousPath = $env:Path
try {
    $env:Path = "$MsysRoot\ucrt64\bin;$testPreviousPath"
    & $makeExecutable -B -C tests all syntax ('CC=' + $gccExecutable.Replace('\', '/')) `
        SHELL=cmd ('PICO_SDK_PATH=' + $PicoSdkPath.Replace('\', '/')) "-j$Jobs"
    if ($LASTEXITCODE -ne 0) { throw 'Host test compilation failed' }
    & $PythonPath tools/run_host_tests.py
    if ($LASTEXITCODE -ne 0) { throw 'Host tests failed; see validation/host-tests.json' }
} finally {
    $env:Path = $testPreviousPath
    Pop-Location
}
