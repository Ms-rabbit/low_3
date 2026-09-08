@echo off
chcp 65001 > nul
cd /d "%~dp0"
if exist "backend\auto_bend.py" (
    cd backend
)
echo ===================================================
echo   灵巧手手指往复弯曲测试 (Bend: -90° ~ +90°)
echo ===================================================
python auto_bend.py %*
pause
