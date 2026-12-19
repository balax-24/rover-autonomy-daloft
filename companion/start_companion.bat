@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title Daloft Autonomous UAV Companion Launcher

REM Find Python 3.11+ or python in PATH
set "PYTHON_CMD=py -3.11"
%PYTHON_CMD% --version >nul 2>nul
if errorlevel 1 set "PYTHON_CMD=py -3"
%PYTHON_CMD% --version >nul 2>nul
if errorlevel 1 set "PYTHON_CMD=python"
%PYTHON_CMD% --version >nul 2>nul
if errorlevel 1 (
  echo [ERROR] Python 3 is required. Install Python 3.11+ and enable PATH / py launcher.
  pause
  exit /b 1
)

REM Ensure isolated .venv exists with companion dependencies
if not exist ".venv\Scripts\python.exe" (
  echo === Creating isolated Python virtual environment ^(.venv^) ===
  %PYTHON_CMD% -m venv .venv || goto :fail
  call ".venv\Scripts\activate.bat" || goto :fail
  python -m pip install --upgrade pip || goto :fail
  echo === Installing companion dependencies ^(pymavlink, opencv, pupil-apriltags^) ===
  python -m pip install -r requirements.txt || goto :fail
) else (
  call ".venv\Scripts\activate.bat" || goto :fail
)

REM Create config.local.json from config.example.json on first run
if not exist "config.local.json" (
  copy /Y "config.example.json" "config.local.json" >nul
  echo [INFO] Created config.local.json from config.example.json. Review telemetry & camera URIs before flight.
)

set "MODE=%~1"
if not "%MODE%"=="" goto :dispatch

:menu
echo.
echo ============================================================
echo   Daloft Aerospace - Rover Autonomy Companion ^(GCS ^& MAVLink^)
echo ============================================================
echo   [1] Live PX4 Companion + GCS          ^(flight mode, :8080^)
echo   [2] Live ArduPilot Companion + GCS    ^(flight mode, :8080^)
echo   [3] Demo / Dashboard UI Preview       ^(observe only, zero TX^)
echo   [4] Props-Off Hardware Bench Audit    ^(bench_check.py^)
echo   [5] Run Unit + Closed-Loop SITL Tests ^(verify all software^)
echo   [6] Calibrate SIYI Camera Lens        ^(calibrate_camera.py^)
echo   [Q] Quit
echo ============================================================
set /p "CHOICE=Select option [1-6, Q]: "

if /I "%CHOICE%"=="1" set "MODE=px4" & goto :dispatch
if /I "%CHOICE%"=="2" set "MODE=ardupilot" & goto :dispatch
if /I "%CHOICE%"=="3" set "MODE=demo" & goto :dispatch
if /I "%CHOICE%"=="4" set "MODE=check" & goto :dispatch
if /I "%CHOICE%"=="5" set "MODE=test" & goto :dispatch
if /I "%CHOICE%"=="6" set "MODE=calib" & goto :dispatch
if /I "%CHOICE%"=="Q" exit /b 0
echo Invalid selection.
goto :menu

:dispatch
if /I "%MODE%"=="px4" (
  echo === Starting Daloft GCS [PX4 LIVE] at http://127.0.0.1:8080 ^(pass: daloft_aero^) ===
  start "" "http://127.0.0.1:8080"
  python server.py --source live --stack px4 --control-mode flight --config config.local.json --bind 127.0.0.1 --port 8080
  goto :end
)
if /I "%MODE%"=="ardupilot" (
  echo === Starting Daloft GCS [ArduPilot LIVE] at http://127.0.0.1:8080 ^(pass: daloft_aero^) ===
  start "" "http://127.0.0.1:8080"
  python server.py --source live --stack ardupilot --control-mode flight --config config.local.json --bind 127.0.0.1 --port 8080
  goto :end
)
if /I "%MODE%"=="demo" (
  echo === Starting Daloft GCS [DEMO OBSERVE] at http://127.0.0.1:8080 ^(pass: daloft_aero^) ===
  start "" "http://127.0.0.1:8080"
  python server.py --source demo --stack px4 --control-mode observe --bind 127.0.0.1 --port 8080
  goto :end
)
if /I "%MODE%"=="check" (
  echo === Running Pre-Flight Hardware Bench Audit ^(PROPS OFF^) ===
  python bench_check.py --config config.local.json --stack px4 --probe-gimbal --camera-sign-check --probe-mavlink
  goto :end
)
if /I "%MODE%"=="test" (
  echo === Running Python Verification Suite ^(Unit + 20Hz Closed-Loop SITL^) ===
  python -B -m unittest -v || goto :fail
  python -B sitl_sim_test.py || goto :fail
  goto :end
)
if /I "%MODE%"=="calib" (
  echo === Running SIYI A8 Mini Camera Intrinsics Calibration ===
  python calibrate_camera.py --source rtsp://192.168.144.25:8554/main.264 --config config.local.json
  goto :end
)

echo Unknown mode "%MODE%". Use: px4, ardupilot, demo, check, test, or calib.
goto :fail

:end
if errorlevel 1 goto :fail
pause
exit /b 0

:fail
echo.
echo [FAILED] Companion launcher exited with an error. Check the output above.
pause
exit /b 1
