@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  where py >nul 2>nul
  if errorlevel 1 (
    python -m venv .venv
  ) else (
    py -3 -m venv .venv
  )
  if errorlevel 1 goto failed
)
".venv\Scripts\python.exe" -m pip install -r requirements.txt
if errorlevel 1 goto failed
echo Dashboard dependencies are ready. Open run_dashboard.cmd.
exit /b 0
:failed
echo Setup failed. Install Python 3.12 with pip, then run this file again.
pause
exit /b 1
