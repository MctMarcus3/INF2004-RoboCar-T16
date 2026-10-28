param(
    [string]$BindAddress = "127.0.0.1",
    [ValidateRange(1,65535)][int]$Port = 1883,
    [string]$PasswordFile = ""
)
$ErrorActionPreference = "Stop"
$brokerBind = $null
if (-not [System.Net.IPAddress]::TryParse($BindAddress, [ref]$brokerBind) -or
    $brokerBind.AddressFamily -ne [System.Net.Sockets.AddressFamily]::InterNetwork -or
    $brokerBind.Equals([System.Net.IPAddress]::Any)) {
    throw "Choose a specific IPv4 interface: 127.0.0.1 for PC tests, or the laptop's Wi-Fi IPv4 for the Pico."
}
$brokerExecutable = Join-Path $env:ProgramFiles "mosquitto\mosquitto.exe"
if (-not (Test-Path -LiteralPath $brokerExecutable)) {
    throw "Mosquitto was not found in Program Files. Install it or update brokerExecutable."
}
$brokerRuntimeDirectory = Join-Path $PSScriptRoot ".runtime"
New-Item -ItemType Directory -Path $brokerRuntimeDirectory -Force | Out-Null
$brokerConfigPath = Join-Path $brokerRuntimeDirectory ("broker-" + $BindAddress + "-" + $Port + ".conf")
$brokerAuthentication = "allow_anonymous true"
if ($PasswordFile) {
    $brokerPasswordsPath = (Resolve-Path -LiteralPath $PasswordFile).Path.Replace("\","/")
    $brokerAuthentication = "allow_anonymous false" + [Environment]::NewLine + "password_file " + $brokerPasswordsPath
}
$brokerConfig = "listener " + $Port + " " + $BindAddress + [Environment]::NewLine +
    $brokerAuthentication + [Environment]::NewLine + "persistence false" + [Environment]::NewLine
[System.IO.File]::WriteAllText($brokerConfigPath, $brokerConfig, [System.Text.UTF8Encoding]::new($false))
Write-Host ("Starting development broker on " + $BindAddress + ":" + $Port + ". Ctrl+C stops this instance.")
Write-Host "No Windows service or firewall setting is changed."
& $brokerExecutable -c $brokerConfigPath -v
