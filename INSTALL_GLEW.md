# 安裝 GLEW (OpenGL Extension Wrangler Library)

為了使用 OpenGL 4.6，需要安裝 GLEW 庫。

## 方法一：使用 vcpkg（推薦）

1. 如果還沒安裝 vcpkg，請先安裝：
```cmd
git clone https://github.com/Microsoft/vcpkg.git
cd vcpkg
bootstrap-vcpkg.bat
```

2. 安裝 GLEW：
```cmd
vcpkg install glew:x64-windows
```

3. 整合到 Visual Studio：
```cmd
vcpkg integrate install
```

4. 在 CMake 時指定 vcpkg toolchain：
```cmd
mkdir build
cd build
cmake .. -G "Visual Studio 17 2022" -A x64 -DCMAKE_TOOLCHAIN_FILE=[vcpkg路徑]/scripts/buildsystems/vcpkg.cmake
cmake --build . --config Release
```

## 方法二：手動下載安裝

1. 從官網下載 GLEW：https://glew.sourceforge.net/
   - 下載 Windows 版本（例如：glew-2.1.0-win32.zip）

2. 解壓縮到一個位置，例如：`C:\Libraries\glew-2.1.0`

3. 在 CMakeLists.txt 中手動指定 GLEW 路徑：
```cmake
# 在 find_package(GLEW REQUIRED) 之前添加
set(GLEW_INCLUDE_DIR "C:/Libraries/glew-2.1.0/include")
set(GLEW_LIBRARY "C:/Libraries/glew-2.1.0/lib/Release/x64/glew32.lib")
```

4. 複製 DLL 到執行檔目錄：
   - 從 `C:\Libraries\glew-2.1.0\bin\Release\x64\glew32.dll` 複製到 `build\Release\`

## 驗證安裝

構建完成後，執行程式應該會顯示：
```
OpenGL 4.6 Core Profile context created successfully!
OpenGL Version: 4.6.x ...
GLSL Version: 4.60 ...
```
