@echo off
chcp 65001 >nul
py -3 "%~dp0test_hid_connection.py"
if errorlevel 1 (
    python "%~dp0test_hid_connection.py"
)
echo.
pause
