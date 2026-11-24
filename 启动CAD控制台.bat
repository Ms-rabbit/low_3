@echo off
cd /d "%~dp0"
echo ====================================================
echo Starting Dexterous Hand CAD Control Console...
echo ====================================================
"C:\Users\admin\AppData\Local\Python\bin\python.exe" "kinematics\cad_control_console.py"
if %errorlevel% neq 0 (
    echo.
    echo Launch failed. Press any key to exit.
    pause
)
