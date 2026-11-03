param(
    [string]$PicoSdkPath = "$env:USERPROFILE\.pico-sdk\sdk\2.3.1",
    [string]$ArmToolchainPath = "$env:USERPROFILE\.pico-sdk\toolchain\15_2_Rel1\bin",
    [string]$MsysRoot = 'C:\msys64',
    [int]$Jobs = 8,
    [switch]$ManualTest,
    [switch]$LineFollowTest,
    [switch]$Publish,
    [string]$PythonPath = ''
)
$ErrorActionPreference = 'Stop'
if ($ManualTest -and $LineFollowTest) { throw 'Choose either ManualTest or LineFollowTest, not both.' }
$projectRoot = Split-Path -Parent $PSScriptRoot
$bashExecutable = Join-Path $MsysRoot 'usr\bin\bash.exe'
foreach ($requiredPath in @($bashExecutable,
    (Join-Path $ArmToolchainPath 'arm-none-eabi-gcc.exe'),
    (Join-Path $PicoSdkPath 'lib\tinyusb\src\tusb.c'),
    (Join-Path $PicoSdkPath 'lib\cyw43-driver\src\cyw43_ctrl.c'),
    (Join-Path $PicoSdkPath 'lib\lwip\src\apps\mqtt\mqtt.c'))) {
    if (-not (Test-Path -LiteralPath $requiredPath)) {
        throw "Missing build dependency: $requiredPath"
    }
}
$previousPath = $env:Path
$previousMsystem = $env:MSYSTEM
try {
    $env:Path = "$ArmToolchainPath;$MsysRoot\ucrt64\bin;$MsysRoot\usr\bin;$previousPath"
    $env:MSYSTEM = 'UCRT64'
    Push-Location -LiteralPath $projectRoot
    try {
        $imageName = if ($LineFollowTest) { 'robocar_line_follow_test' } elseif ($ManualTest) { 'robocar_mqtt_bench' } else { 'robocar_full_system' }
        $manualFlag = if ($ManualTest) { '1' } else { '0' }
        $lineFlag = if ($LineFollowTest) { '1' } else { '0' }
        $arguments = @('-C', 'build_make', "-j$Jobs", 'SMP=1', 'CONSOLE=usb_cdc',
            'WIFI=cyw43', 'WIFI_JOIN=1', 'WIFI_NETIF=1', 'WIFI_DHCP=1',
            'WIFI_DNS=1', 'WIFI_UDP=0', 'WIFI_TCP=0', 'BUDDY1=1',
            ('MQTT_MANUAL_TEST=' + $manualFlag), ('EXE_FILE=' + $imageName),
            ('LINE_FOLLOW_TEST=' + $lineFlag),
            ('PICO_SDK_PATH=' + $PicoSdkPath.Replace('\', '/')))
        # Separate argv values preserve spaces in the workspace/SDK paths.
        & $bashExecutable --noprofile --norc -c 'exec /usr/bin/make "$@"' 'robocar-build' @arguments
        if ($LASTEXITCODE -ne 0) { throw "Firmware build failed ($LASTEXITCODE)" }
        Get-Item -LiteralPath (Join-Path $projectRoot ('build_make\' + $imageName + '.uf2')) |
            Select-Object FullName, Length, LastWriteTime
        if ($Publish) {
            if (-not $PythonPath) {
                $localPython = Join-Path $projectRoot 'telemetry_gui\.venv\Scripts\python.exe'
                $PythonPath = if (Test-Path -LiteralPath $localPython) { $localPython } else { (Get-Command python -ErrorAction Stop).Source }
            }
            $publishArguments = @('tools/publish_firmware.py')
            if ($ManualTest) { $publishArguments += '--manual-test' }
            if ($LineFollowTest) { $publishArguments += '--line-follow-test' }
            & $PythonPath @publishArguments
            if ($LASTEXITCODE -ne 0) { throw 'Firmware publication/ELF verification failed' }
        }
    } finally { Pop-Location }
} finally {
    $env:Path = $previousPath
    $env:MSYSTEM = $previousMsystem
}
