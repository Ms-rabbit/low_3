@echo off
chcp 65001 >nul
python "%~dp0test_hid_connection.py"
echo.
pause
