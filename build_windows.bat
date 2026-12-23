@echo off
REM Build IceOverlay for X-Plane 11 (Windows 64-bit)
REM Usage: build_windows.bat C:\path\to\XPSDK303

if "%~1"=="" (
    echo Usage: build_windows.bat C:\path\to\XPSDK303
    echo Download SDK: https://developer.x-plane.com/sdk/plugin-sdk-downloads/
    exit /b 1
)

cmake -S . -B build -A x64 -DXPSDK_DIR="%~1" || exit /b 1
cmake --build build --config Release || exit /b 1
ctest --test-dir build -C Release --output-on-failure || exit /b 1

if not exist "64" mkdir "64"
copy /Y "build\Release\win.xpl" "64\win.xpl" || exit /b 1

echo.
echo DONE! Copy this entire IceOverlay folder into:
echo   X-Plane 11\Resources\plugins\IceOverlay\
