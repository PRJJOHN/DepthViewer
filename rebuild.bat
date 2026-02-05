@echo off
echo Cleaning and rebuilding RealSense Point Cloud Viewer...

echo Removing old build directory...
if exist build rmdir /s /q build

echo Creating new build directory...
mkdir build
cd build

echo Generating Visual Studio project...
cmake .. -G "Visual Studio 17 2022" -A x64

if %ERRORLEVEL% NEQ 0 (
    echo CMake generation failed!
    pause
    exit /b 1
)

echo.
echo Building project (Release)...
cmake --build . --config Release

if %ERRORLEVEL% EQ 0 (
    echo.
    echo ========================================
    echo Build successful!
    echo ========================================
    echo.
    echo Executable: build\Release\RealSensePointCloudViewer.exe
    echo.
    echo To run:
    echo   cd build\Release
    echo   RealSensePointCloudViewer.exe
    echo.
) else (
    echo Build failed!
)

pause
