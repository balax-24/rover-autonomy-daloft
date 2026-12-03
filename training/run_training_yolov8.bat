@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title Daloft YOLOv8 Two-Class Training

set "PYTHON_CMD=py -3.11"
%PYTHON_CMD% --version >nul 2>nul
if errorlevel 1 set "PYTHON_CMD=python"
%PYTHON_CMD% --version >nul 2>nul
if errorlevel 1 (
  echo Python 3.11 is required. Install it from https://www.python.org/downloads/
  echo Enable the Python launcher or add python.exe to PATH, then run this file again.
  pause
  exit /b 1
)

if not exist "dataset\data.yaml" (
  echo Missing dataset\data.yaml
  echo See SOFTWARE_PLAN.md for the expected folder layout and class names.
  pause
  exit /b 1
)

if not exist ".venv" (
  echo === Creating isolated Python environment ===
  %PYTHON_CMD% -m venv .venv || goto :fail
)
call ".venv\Scripts\activate.bat" || goto :fail
python -m pip install --upgrade pip || goto :fail
echo === Installing training dependencies ===
python -m pip install "ultralytics>=8.2,<9" pyyaml || goto :fail

echo === Checking CUDA ===
python -c "import torch; print('PyTorch:',torch.__version__); print('CUDA available:',torch.cuda.is_available()); print('GPU:',torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU fallback')"
if errorlevel 1 goto :fail

if not exist "work\logs" mkdir "work\logs"
for /f %%i in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd_HHmmss"') do set "RUN_ID=%%i"
echo === Training one YOLOv8 model with rover_apriltag and landing_qr classes ===
python train_yolov8.py --data dataset\data.yaml --project work\runs --name daloft_%RUN_ID% %* > "work\logs\training_%RUN_ID%.log" 2>&1
if errorlevel 1 (
  echo Training failed. See work\logs\training_%RUN_ID%.log
  goto :fail
)

echo === Exporting ONNX candidate ===
python train_yolov8.py --export-only "work\runs\daloft_%RUN_ID%\weights\best.pt" --format onnx >> "work\logs\training_%RUN_ID%.log" 2>&1
if errorlevel 1 (
  echo Training succeeded, but ONNX export failed. See the log.
  goto :fail
)
echo.
echo ===== COMPLETE =====
echo Weights: work\runs\daloft_%RUN_ID%\weights\best.pt
echo Export:  work\runs\daloft_%RUN_ID%\weights\best.onnx
echo Log:     work\logs\training_%RUN_ID%.log
explorer "work\runs\daloft_%RUN_ID%"
pause
exit /b 0

:fail
echo.
echo ===== FAILED. Review the message and log above. =====
pause
exit /b 1
