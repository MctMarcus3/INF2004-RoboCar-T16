@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  call "%~dp0setup_dashboard.cmd"
  if errorlevel 1 exit /b 1
)
".venv\Scripts\python.exe" dashboard.py %*
if errorlevel 1 pause
