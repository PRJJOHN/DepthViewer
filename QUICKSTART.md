# 快速開始指南

## 1. 前置需求檢查

確保你已經安裝：
- Visual Studio 2019 或更新版本（需要 C++ 開發工具）
- CMake 3.10 或更新版本
- Intel RealSense 攝影機已連接
- **GLEW 庫**（用於 OpenGL 4.6 支持）

### 安裝 GLEW

**快速安裝（使用 vcpkg）：**
```cmd
# 如果沒有 vcpkg，先安裝它
git clone https://github.com/Microsoft/vcpkg.git
cd vcpkg
bootstrap-vcpkg.bat

# 安裝 GLEW
vcpkg install glew:x64-windows
vcpkg integrate install
```

詳細安裝說明請參考 `INSTALL_GLEW.md`

## 2. 構建步驟

### 方法一：使用批次腳本（推薦）
直接雙擊執行 `build.bat`

### 方法二：手動構建
```cmd
mkdir build
cd build
cmake .. -G "Visual Studio 16 2019" -A x64
cmake --build . --config Release
```

如果你使用不同版本的 Visual Studio：
- VS 2022: `cmake .. -G "Visual Studio 17 2022" -A x64`
- VS 2017: `cmake .. -G "Visual Studio 15 2017" -A x64`

## 3. 運行程式

```cmd
cd build\Release
RealSensePointCloudViewer.exe
```

## 4. 使用說明

程式啟動後會出現兩個視窗：

1. **RealSense Color** - OpenCV 視窗，顯示彩色影像
2. **RealSense Point Cloud Viewer** - OpenGL 視窗，顯示 3D 點雲

### 操作控制
- **滑鼠左鍵拖曳**：旋轉點雲視角
- **滑鼠滾輪**：縮放視圖
- **ESC 鍵**：關閉程式

## 5. 常見問題

### 問題：找不到 realsense2.dll
**解決方法**：DLL 文件應該會自動複製到執行檔目錄。如果沒有，請手動複製：
```cmd
copy Driver\realsense2\bin\x64\*.dll build\Release\
```

### 問題：攝影機無法啟動
**解決方法**：
1. 確認攝影機已正確連接
2. 檢查是否有其他程式（如 RealSense Viewer）正在使用攝影機
3. 嘗試重新插拔攝影機

### 問題：CMake 找不到 OpenCV
**解決方法**：
1. 確認 OpenCV 路徑正確：`D:/lips_metric_project/flutter_vision_win_deps/opencv`
2. 如果路徑不同，請修改 `CMakeLists.txt` 第 8 行的路徑

### 問題：編譯錯誤
**解決方法**：
1. 確保已安裝 Visual Studio C++ 開發工具
2. 確保 CMake 版本 >= 3.10
3. 嘗試清理並重新構建：
```cmd
rmdir /s /q build
mkdir build
cd build
cmake .. -G "Visual Studio 16 2019" -A x64
cmake --build . --config Release
```

## 6. 功能特點

- ✓ 即時彩色影像顯示
- ✓ 3D 點雲視覺化，帶真實顏色
- ✓ 互動式視角控制
- ✓ 深度過濾（0.1m - 5.0m）
- ✓ 自動對齊深度與彩色影像

## 7. 效能調整

如果點雲顯示卡頓，可以在 `src/main.cpp` 中調整：

- 降低解析度（第 76-77 行）：
```cpp
cfg.enable_stream(RS2_STREAM_COLOR, 424, 240, RS2_FORMAT_BGR8, 30);
cfg.enable_stream(RS2_STREAM_DEPTH, 424, 240, RS2_FORMAT_Z16, 30);
```

- 增加點的大小（第 181 行）：
```cpp
glPointSize(3.0f);  // 預設是 2.0f
```

- 調整深度範圍（第 125 行）：
```cpp
if (vertices_ptr[i].z > 0.2f && vertices_ptr[i].z < 3.0f) {  // 縮小範圍
```
