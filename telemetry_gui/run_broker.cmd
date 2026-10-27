@echo off
setlocal
cd /d "%~dp0"
set "brokerAddress=%~1"
if not defined brokerAddress set /p "brokerAddress=Broker laptop Wi-Fi IPv4 address (use ipconfig): "
if not defined brokerAddress exit /b 1
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_local_broker.ps1" -BindAddress "%brokerAddress%" -Port 1883
if errorlevel 1 pause
