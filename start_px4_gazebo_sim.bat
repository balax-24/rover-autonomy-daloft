@echo off
setlocal
REM One-Click Windows Launcher for Daloft Aerospace PX4 + Gazebo Harmonic SITL (via WSL2)
REM Usage examples:
REM   start_px4_gazebo_sim.bat
REM   start_px4_gazebo_sim.bat --rover-mode linear --rover-speed 0.5
REM   start_px4_gazebo_sim.bat --rover-mode stationary
REM   start_px4_gazebo_sim.bat --rover-mode oval --gps-denied
REM   start_px4_gazebo_sim.bat --rover-mode linear --rover-speed 0.5 --gps-denied --wind 4.0
REM   start_px4_gazebo_sim.bat --headless

echo ========================================================================
echo   Daloft Aerospace - Full PX4 SITL + Gazebo Harmonic Simulation (WSL2)
echo ========================================================================
echo.
echo   Gazebo 3D Window  : Launching native app via VcXsrv (or WSLg)
echo   Autonomous Demo   : Auto-arms and takes off automatically once ready (~12s)
echo   Optional GCS HUD  : http://127.0.0.1:8080  (pass: daloft_aero)
echo.

set "SIM_ARGS=%*"
if "%SIM_ARGS%"=="" (
  set "SIM_ARGS=--gui --auto-launch --rover-mode circle --rover-speed 0.5"
) else (
  set "SIM_ARGS=--gui --auto-launch %SIM_ARGS%"
)

REM Start VcXsrv (:1) only if not already listening on 127.0.0.1:6001, then start Windows X11 relay
if exist "C:\Program Files\VcXsrv\vcxsrv.exe" (
  powershell -NoProfile -Command "$c = New-Object Net.Sockets.TcpClient; try { $c.Connect('127.0.0.1', 6001); $c.Close() } catch { Start-Process 'C:\Program Files\VcXsrv\vcxsrv.exe' -ArgumentList ':1','-multiwindow','-ac','-listen','tcp','-nowgl' }"
  if exist "%~dp0companion\.venv\Scripts\python.exe" (
    start "" /min "%~dp0companion\.venv\Scripts\python.exe" -u "%~dp0px4_gazebo_sim\x11_win_bridge.py" --x11-port 6001
  )
)

echo Launching WSL simulation with args: %SIM_ARGS%
echo Press Ctrl+C in this window to cleanly stop Gazebo, PX4, RTSP, and Companion.
echo.

wsl -e bash /mnt/d/Projects/Internship/Daloft/px4_gazebo_sim/launch_all.sh %SIM_ARGS%

endlocal
