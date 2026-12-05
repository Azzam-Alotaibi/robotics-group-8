@echo off
cd /d "%~dp0"
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" run_demo.py --show
) else (
  python run_demo.py --show
)
pause
