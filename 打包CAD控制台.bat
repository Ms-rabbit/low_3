@echo off
chcp 65001 >nul
cd /d "%~dp0"
set ROOT=%CD%

echo ====================================================
echo   正在打包 灵巧手闭环CAD控制台 (免安装独立版)...
echo ====================================================

"C:\Users\admin\AppData\Local\Python\bin\python.exe" -m PyInstaller --noconfirm --clean --onedir --console --name "灵巧手闭环CAD控制台" --paths "%ROOT%\kinematics" --add-data "%ROOT%\3f-URDF\urdf\3f-URDF_fixed.urdf;3f-URDF/urdf" --add-data "%ROOT%\3f-URDF\meshes;3f-URDF/meshes" --collect-all mujoco --collect-all glfw --exclude-module torch --exclude-module torchvision --exclude-module pandas --exclude-module IPython --exclude-module jedi --exclude-module zmq --exclude-module tornado --exclude-module websockets --exclude-module lxml --distpath "%ROOT%\cad_console_release" --workpath "%ROOT%\cad_console_release\_build" --specpath "%ROOT%\cad_console_release" "%ROOT%\kinematics\cad_control_console.py"

if %errorlevel% neq 0 (
    echo [ERROR] 打包失败！
    pause
    exit /b 1
)

powershell -NoProfile -Command "Compress-Archive -Path '%ROOT%\cad_console_release\灵巧手闭环CAD控制台' -DestinationPath '%ROOT%\灵巧手闭环CAD控制台_免安装独立版.zip' -Force"

echo.
echo ====================================================
echo   打包完成！
echo   目录: cad_console_release\灵巧手闭环CAD控制台
echo   压缩包: 灵巧手闭环CAD控制台_免安装独立版.zip
echo ====================================================
pause
