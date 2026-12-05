@echo off
cd /d "%~dp0"
python -m venv .venv
if errorlevel 1 goto failed
".venv\Scripts\python.exe" -m pip install -r requirements.txt
if errorlevel 1 goto failed
echo Setup complete. Open DEMO_WINDOWS.cmd to run.
pause
exit /b 0
:failed
echo Setup failed. Check the error above and your Python installation.
pause
exit /b 1
