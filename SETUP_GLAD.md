# 設置 GLAD 教學

GLAD 是一個 OpenGL 加載器，用於載入 OpenGL 4.6 的函數。相比 GLEW，GLAD 的優點是：
- 不需要額外的 DLL 文件
- 更輕量級
- 可以客製化只載入需要的 OpenGL 版本

## 步驟 1：生成 GLAD 文件

1. 開啟網頁：https://glad.dav1d.de/

2. 配置設置：
   - **Language（語言）**: C/C++
   - **Specification（規範）**: OpenGL
   - **gl**: Version 4.6
   - **Profile（配置）**: Core
   - **Options（選項）**: 勾選 `Generate a loader`

3. 點擊 **GENERATE** 按鈕

4. 下載生成的 ZIP 文件（glad.zip）

5. 解壓縮到任意位置（例如：`C:\Downloads\glad`）

## 步驟 2：複製 GLAD 文件到專案

解壓後的 GLAD 資料夾結構應該是：
```
glad/
├── include/
│   ├── glad/
│   │   └── glad.h
│   └── KHR/
│       └── khrplatform.h
└── src/
    └── glad.c
```

### 方法一：使用批次腳本（推薦）
```cmd
copy_glad_files.bat C:\Downloads\glad
```

### 方法二：手動複製
```cmd
mkdir src\glad\include
mkdir src\glad\src

xcopy /E /I /Y C:\Downloads\glad\include\* src\glad\include\
xcopy /Y C:\Downloads\glad\src\glad.c src\glad\src\
```

## 步驟 3：驗證文件結構

確認你的專案目錄中有以下文件：
```
GL_RGB_Viewer/
├── src/
│   ├── glad/
│   │   ├── include/
│   │   │   ├── glad/
│   │   │   │   └── glad.h
│   │   │   └── KHR/
│   │   │       └── khrplatform.h
│   │   └── src/
│   │       └── glad.c
│   └── main.cpp
├── shaders/
├── CMakeLists.txt
└── ...
```

## 步驟 4：構建專案

```cmd
rebuild.bat
```

或手動構建：
```cmd
rmdir /s /q build
mkdir build
cd build
cmake .. -G "Visual Studio 17 2022" -A x64
cmake --build . --config Release
```

## 常見問題

### Q: 找不到 glad.h
**A**: 確認 `src/glad/include/glad/glad.h` 文件存在。如果不存在，重新執行步驟 2。

### Q: 編譯錯誤：無法解析的外部符號 gladLoadGL
**A**: 確認 `src/glad/src/glad.c` 已經被加入到 CMake 的 `add_executable` 中。

### Q: 程式執行時顯示 "Failed to initialize GLAD"
**A**: 這表示 OpenGL context 創建失敗或 OpenGL 驅動不支持 4.6。請確認：
- 顯示卡驅動是最新版本
- 顯示卡支持 OpenGL 4.6

## 快速開始（完整流程）

```cmd
# 1. 打開 GLAD 生成器
start https://glad.dav1d.de/

# 2. 配置並下載 ZIP（手動操作）

# 3. 複製文件（假設下載到 Downloads）
copy_glad_files.bat %USERPROFILE%\Downloads\glad

# 4. 構建專案
rebuild.bat

# 5. 運行
cd build\Release
RealSensePointCloudViewer.exe
```
