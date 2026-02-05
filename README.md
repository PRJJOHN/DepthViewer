# RealSense Point Cloud Viewer

This application uses Intel RealSense RGBD camera to capture color and depth data, displays the color image using OpenCV, and renders a 3D point cloud using OpenGL.

## Features

- Real-time color image display using OpenCV
- 3D point cloud visualization with true colors from RGB camera
- Interactive point cloud viewer:
  - Mouse drag to rotate
  - Mouse wheel to zoom
  - ESC key to exit

## Requirements

- Intel RealSense D400 series camera
- Windows 10/11
- Visual Studio 2019 or later
- CMake 3.10 or later
- OpenGL 4.6 compatible GPU

## Dependencies

- RealSense SDK 2.x (included in Driver/realsense2)
- OpenCV (path: D:/lips_metric_project/flutter_vision_win_deps/opencv)
- OpenGL 4.6 (included in Windows)
- GLAD (OpenGL loader - see SETUP_GLAD.md for installation)

## Build Instructions

### Step 1: Setup GLAD (First time only)

1. Visit https://glad.dav1d.de/ and generate GLAD files:
   - Language: C/C++
   - Specification: OpenGL
   - gl: Version 4.6
   - Profile: Core
   - Check: Generate a loader

2. Download and extract the ZIP file

3. Copy files to project:
```bash
copy_glad_files.bat [path_to_extracted_glad]
```

**See SETUP_GLAD.md for detailed instructions**

### Step 2: Build Project

1. Use the rebuild script:
```bash
rebuild.bat
```

Or manually:
```bash
mkdir build
cd build
cmake .. -G "Visual Studio 17 2022" -A x64
cmake --build . --config Release
```

## Running

1. Connect your RealSense camera
2. Run the executable:
```bash
cd Release
RealSensePointCloudViewer.exe
```

3. Two windows will appear:
   - "RealSense Color": Shows the live color feed
   - "RealSense Point Cloud Viewer": Shows the 3D point cloud

## Controls

- **Left Mouse Drag**: Rotate the point cloud
- **Mouse Wheel**: Zoom in/out
- **ESC**: Exit the application

## Troubleshooting

If you encounter DLL errors:
- Make sure `realsense2.dll` is in the same directory as the executable
- The build process should copy it automatically
- If not, manually copy from `Driver/realsense2/bin/realsense2.dll`

If the camera doesn't start:
- Check if RealSense Viewer can detect the camera
- Make sure no other application is using the camera
- Try unplugging and replugging the camera
