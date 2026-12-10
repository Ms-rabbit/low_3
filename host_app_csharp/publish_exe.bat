@echo off
cd /d "%~dp0"
echo ===================================================
echo [HandHostApp] Publishing Release Win-x64 ...
echo ===================================================
set DOTNET_ROOT=%USERPROFILE%\.dotnet
set PATH=%USERPROFILE%\.dotnet;%PATH%

dotnet publish HandHostApp.csproj -c Release -r win-x64 --self-contained true -p:PublishSingleFile=true -p:DebugType=none -p:DebugSymbols=false -o ./publish
if errorlevel 1 (
    echo.
    echo ===================================================
    echo [ERROR] Publish failed!
    echo Please make sure HandHostApp.exe is CLOSED before publishing!
    echo ===================================================
    pause
    exit /b 1
)

echo.
echo ===================================================
echo [SUCCESS] Output: publish\HandHostApp.exe
echo Done!
echo ===================================================
pause
