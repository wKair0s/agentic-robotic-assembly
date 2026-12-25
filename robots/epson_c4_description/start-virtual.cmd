@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
    echo Install the M3 environment first. See README.md
    pause
    exit /b 1
)
".venv\Scripts\python.exe" m3.py --backend virtual --exchange "\\ROBOTWORK01\Users\robotAdmin\Desktop\Transfer\M3Sync"
if errorlevel 1 pause
