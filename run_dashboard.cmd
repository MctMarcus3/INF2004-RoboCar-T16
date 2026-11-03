@echo off
setlocal
rem Always launch the GUI from this checkout, regardless of the caller's folder.
call "%~dp0telemetry_gui\run_dashboard.cmd" %*
exit /b %errorlevel%
