@echo off
setlocal
pushd "%~dp0.."
set PYTHONUTF8=1
choice /C SR /M "Record only: S = SIM 8765, R = REAL 8766 (no motion)"
if errorlevel 3 goto end
if errorlevel 2 goto real
if errorlevel 1 goto sim
goto end
:real
python scripts\brush_lab.py real R 30
goto done
:sim
python scripts\brush_lab.py sim S 30
:done
if not errorlevel 1 start "" explorer.exe "%CD%\Log\brush"
:end
pause
popd
