@echo off
echo Building RealSense Point Cloud Viewer...

if not exist build mkdir build
cd build

echo Generating Visual Studio project...
cmake .. -G "Visual Studio 17 2022" -A x64

if %ERRORLEVEL% NEQ 0 (
    echo CMake generation failed!
    echo.
    echo Trying Visual Studio 2019...
    cmake .. -G "Visual Studio 16 2019" -A x64

    if %ERRORLEVEL% NEQ 0 (
        echo CMake generation failed with both VS 2022 and VS 2019!
        echo.
        echo Please check:
        echo   1. Visual Studio is installed with C++ development tools
        echo   2. CMake is installed and in PATH
        echo.
        echo Or manually run:
        echo   cmake .. -G "Visual Studio 17 2022" -A x64
        pause
        exit /b 1
    )
)

echo.
echo Building project...
cmake --build . --config Release

if %ERRORLEVEL% EQ 0 (
    echo.
    echo Build successful!
    echo Executable location: build\Release\RealSensePointCloudViewer.exe
    echo.
    echo To run the application:
    echo   cd build\Release
    echo   RealSensePointCloudViewer.exe
) else (
    echo Build failed!
)

pause
