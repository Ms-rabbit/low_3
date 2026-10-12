@echo off
chcp 65001 >nul
echo ===================================================
echo 正在编译发布 灵巧手独立免安装上位机 (Release Win-x64)...
echo ===================================================
set DOTNET_ROOT=%USERPROFILE%\.dotnet
set PATH=%USERPROFILE%\.dotnet;%PATH%

dotnet publish -c Release -r win-x64 --self-contained true -p:PublishSingleFile=true -o ./publish

echo.
echo ===================================================
echo 发布完成！输出程序: publish\HandHostApp.exe
echo 目标机器无需安装任何 .NET 环境，直接外发拷贝即用！
echo ===================================================
pause
