# Multi-View 3D Reconstruction with TSDF Fusion

## Overview

利用 RealSense 攝影機（D415/D435）在不同時刻拍攝的 IR/RGB 影像，估計相機位姿，透過 TSDF 融合多幀深度與顏色資訊，最終重建帶有正確顏色的曲面模型。

**工作距離：30 cm ~ 1 m**

---

## 1. RealSense 規格參考

### D435 規格 (常用型號)

| 參數 | 數值 |
|------|------|
| 深度 FOV | 87° × 58° (H × V) |
| RGB FOV | 69° × 42° (H × V) |
| 深度解析度 | 1280 × 720 @ 30fps |
| RGB 解析度 | 1920 × 1080 @ 30fps |
| 最小深度距離 | ~0.28 m |
| 深度精度 @1m | < 2% (約 2cm 誤差) |
| 深度精度 @0.5m | < 1% (約 5mm 誤差) |
| IR 投影器 | 有 (結構光點陣) |

### 工作範圍分析 (30cm - 1m)

```
                    RealSense 視野範圍 (D435, 87° H-FOV)

        30cm                      1m
         │                         │
         ▼                         ▼
    ┌────┴────┐              ┌─────┴─────┐
    │  ~52cm  │              │  ~173cm   │    ← 水平可視寬度
    │  寬度   │              │   寬度    │
    └─────────┘              └───────────┘

    在 30cm: tan(43.5°) × 0.3 × 2 ≈ 0.52m
    在 1m:   tan(43.5°) × 1.0 × 2 ≈ 1.73m
```

---

## 2. TSDF Volume 參數設計

### 針對近距離高精度重建

```cpp
struct VolumeParams {
    // ===== 體素網格尺寸 =====
    // 工作範圍 1m，留一些餘量
    float size_x = 1.2f;   // 1.2 meters
    float size_y = 1.2f;   // 1.2 meters
    float size_z = 1.0f;   // 1.0 meters (深度方向: 0.3m ~ 1.0m = 0.7m，留餘量)

    // ===== 體素解析度 =====
    // 目標精度: ~2mm (配合 RealSense 在 0.5m 的精度)
    int resolution_x = 600;  // 1.2m / 600 = 2mm
    int resolution_y = 600;  // 1.2m / 600 = 2mm
    int resolution_z = 500;  // 1.0m / 500 = 2mm

    // ===== TSDF 參數 =====
    // 截斷距離: 通常設為 3~5 倍體素大小
    float truncation_distance = 0.01f;  // 10mm = 5 × 2mm

    // 最大融合權重
    float max_weight = 100.0f;

    // ===== 計算屬性 =====
    float voxel_size() const { return size_x / resolution_x; }  // ~2mm

    // 記憶體估算: 600 × 600 × 500 × sizeof(TSDFVoxel)
    // 若 TSDFVoxel = 8 bytes → ~1.44 GB
    // 若 TSDFVoxel = 16 bytes → ~2.88 GB
};
```

### 記憶體優化選項

```cpp
// 選項 A: 精簡版體素 (8 bytes)
struct TSDFVoxelCompact {
    int16_t tsdf;        // 2 bytes, 固定點數 [-32768, 32767] → [-1, 1]
    uint16_t weight;     // 2 bytes
    uint8_t r, g, b;     // 3 bytes
    uint8_t reserved;    // 1 byte (對齊)
};

// 選項 B: 完整版體素 (16 bytes)
struct TSDFVoxelFull {
    float tsdf;          // 4 bytes
    float weight;        // 4 bytes
    uint8_t r, g, b;     // 3 bytes
    uint8_t color_weight;// 1 byte
    uint32_t reserved;   // 4 bytes (對齊/未來擴充)
};

// 選項 C: Sparse Voxel (只儲存有資料的體素)
// 使用 hash map: unordered_map<VoxelIndex, TSDFVoxel>
// 適合大範圍但物體佔比小的情況
```

### 不同精度需求的參數配置

| 用途 | 體素大小 | 解析度 | 記憶體 |
|------|----------|--------|--------|
| 快速預覽 | 5mm | 240³ | ~110 MB |
| 標準重建 | 2mm | 600×600×500 | ~1.4 GB |
| 高精度 | 1mm | 1200×1200×1000 | ~11.5 GB |

---

## 3. 系統架構

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                        Pipeline (30cm ~ 1m 工作距離)                         │
└─────────────────────────────────────────────────────────────────────────────┘

  RealSense D435
  ┌──────────────────────────────────────┐
  │  IR Left ──┐                         │
  │  IR Right ─┼─► Depth (0.3m ~ 1.0m)   │
  │  RGB ──────┘                         │
  └──────────────────┬───────────────────┘
                     │
         ┌───────────┴───────────┐
         ▼                       ▼
  ┌──────────────┐       ┌──────────────┐
  │    Depth     │       │     RGB      │
  │   640×480    │       │   640×480    │
  │    16-bit    │       │    BGR       │
  └──────┬───────┘       └──────┬───────┘
         │                      │
         ▼                      │
  ┌──────────────┐              │
  │ Depth Filter │              │
  │ - 去除 <0.28m│              │
  │ - 去除 >1.0m │              │
  └──────┬───────┘              │
         │                      │
         ▼                      │
  ┌──────────────┐              │
  │    Pose      │              │
  │  Estimation  │              │
  └──────┬───────┘              │
         │                      │
         ▼                      ▼
  ┌─────────────────────────────────────┐
  │      TSDF Volume (1.2m × 1.2m × 1m) │
  │      Resolution: 600 × 600 × 500    │
  │      Voxel size: 2mm                │
  └──────────────────┬──────────────────┘
                     │
                     ▼
  ┌──────────────────────────────────────┐
  │   Marching Cubes + Color Interp      │
  └──────────────────┬───────────────────┘
                     │
                     ▼
  ┌──────────────────────────────────────┐
  │         Colored 3D Mesh              │
  └──────────────────────────────────────┘
```

---

## 4. RealSense 擷取模組

```cpp
class RealSenseCapture {
public:
    struct CaptureConfig {
        int depth_width = 640;
        int depth_height = 480;
        int depth_fps = 30;

        int color_width = 640;
        int color_height = 480;
        int color_fps = 30;

        // 深度範圍過濾
        float min_depth = 0.28f;  // RealSense D435 最小距離
        float max_depth = 1.0f;   // 工作範圍上限

        // 深度濾波器
        bool enable_spatial_filter = true;
        bool enable_temporal_filter = true;
        bool enable_hole_filling = false;
    };

    struct FrameData {
        cv::Mat depth;          // CV_16UC1, unit: mm
        cv::Mat color;          // CV_8UC3, BGR
        cv::Mat ir_left;        // CV_8UC1
        cv::Mat ir_right;       // CV_8UC1

        rs2_intrinsics depth_intrinsics;
        rs2_intrinsics color_intrinsics;
        rs2_extrinsics depth_to_color;

        double timestamp;
    };

    RealSenseCapture(const CaptureConfig& config);
    ~RealSenseCapture();

    bool initialize();
    bool capture(FrameData& frame);

    // 取得對齊後的影像 (RGB 對齊到 Depth)
    bool captureAligned(FrameData& frame);

private:
    rs2::pipeline pipeline_;
    rs2::config config_;
    rs2::align align_to_depth_{RS2_STREAM_DEPTH};

    // 濾波器
    rs2::spatial_filter spatial_filter_;
    rs2::temporal_filter temporal_filter_;
    rs2::threshold_filter threshold_filter_;

    CaptureConfig capture_config_;
};
```

### 深度對齊到彩色

```cpp
bool RealSenseCapture::captureAligned(FrameData& frame) {
    rs2::frameset frameset = pipeline_.wait_for_frames();

    // 對齊 depth 到 color 座標系
    rs2::align align_to_color(RS2_STREAM_COLOR);
    frameset = align_to_color.process(frameset);

    // 套用深度過濾
    rs2::depth_frame depth = frameset.get_depth_frame();
    depth = threshold_filter_.process(depth);  // 過濾 min/max 距離

    if (capture_config_.enable_spatial_filter)
        depth = spatial_filter_.process(depth);
    if (capture_config_.enable_temporal_filter)
        depth = temporal_filter_.process(depth);

    // 轉換為 OpenCV Mat
    frame.depth = cv::Mat(
        cv::Size(depth.get_width(), depth.get_height()),
        CV_16UC1,
        (void*)depth.get_data(),
        cv::Mat::AUTO_STEP
    ).clone();

    rs2::video_frame color = frameset.get_color_frame();
    frame.color = cv::Mat(
        cv::Size(color.get_width(), color.get_height()),
        CV_8UC3,
        (void*)color.get_data(),
        cv::Mat::AUTO_STEP
    ).clone();

    // 取得內外參
    auto depth_profile = depth.get_profile().as<rs2::video_stream_profile>();
    auto color_profile = color.get_profile().as<rs2::video_stream_profile>();

    frame.depth_intrinsics = depth_profile.get_intrinsics();
    frame.color_intrinsics = color_profile.get_intrinsics();
    frame.depth_to_color = depth_profile.get_extrinsics_to(color_profile);

    frame.timestamp = frameset.get_timestamp();

    return true;
}
```

---

## 5. TSDF 融合模組

```cpp
class TSDFVolume {
public:
    // 針對 30cm~1m 工作距離的預設參數
    static VolumeParams defaultParamsForCloseRange() {
        VolumeParams params;
        params.size_x = 1.2f;
        params.size_y = 1.2f;
        params.size_z = 1.0f;
        params.resolution_x = 600;
        params.resolution_y = 600;
        params.resolution_z = 500;
        params.truncation_distance = 0.01f;  // 10mm
        params.max_weight = 100.0f;
        return params;
    }

    TSDFVolume(const VolumeParams& params);

    // 融合一幀 (深度 + 顏色已對齊)
    void integrate(
        const cv::Mat& depth,           // CV_16UC1, mm
        const cv::Mat& color,           // CV_8UC3, BGR (已對齊到 depth)
        const Eigen::Matrix4f& camera_pose,
        const rs2_intrinsics& intrinsics
    );

    // 為 Frame-to-Model ICP 產生頂點/法向量圖
    void raycast(
        const Eigen::Matrix4f& camera_pose,
        const rs2_intrinsics& intrinsics,
        cv::Mat& vertex_map,    // CV_32FC3
        cv::Mat& normal_map     // CV_32FC3
    );

    // 重置
    void reset();

    // 取得參數
    const VolumeParams& params() const { return params_; }

private:
    VolumeParams params_;
    std::vector<TSDFVoxelCompact> voxels_;

    // 座標轉換
    Eigen::Vector3f volumeOrigin() const;  // 體素網格原點 (世界座標)
};
```

### Volume 原點設定

```cpp
// 體素網格原點設定 (讓物體在網格中心)
Eigen::Vector3f TSDFVolume::volumeOrigin() const {
    // 工作距離 0.3m ~ 1.0m，中心約在 0.65m
    // 將網格原點設在相機前方，物體大致在中央

    return Eigen::Vector3f(
        -params_.size_x / 2.0f,  // X: 左右置中
        -params_.size_y / 2.0f,  // Y: 上下置中
        0.25f                     // Z: 從 0.25m 開始 (留一點餘量給 0.3m 最小距離)
    );
}
```

---

## 6. 相機位姿追蹤

### 針對近距離的 ICP 參數

```cpp
class PoseTracker {
public:
    struct ICPParams {
        // 針對 30cm~1m 距離優化
        float max_correspondence_distance = 0.02f;  // 2cm (近距離可以設小一點)
        int max_iterations = 30;
        float transformation_epsilon = 1e-6f;
        float fitness_epsilon = 1e-6f;

        // Point-to-Plane ICP 需要法向量
        bool use_point_to_plane = true;
    };

    // Frame-to-Model 追蹤 (推薦)
    TrackingResult trackFrameToModel(
        const cv::Mat& depth,
        const cv::Mat& vertex_map_model,  // 從 TSDF raycast 得到
        const cv::Mat& normal_map_model,
        const rs2_intrinsics& intrinsics,
        const Eigen::Matrix4f& initial_guess
    );

private:
    ICPParams icp_params_;
};
```

---

## 7. 曲面提取與顏色

```cpp
struct ColoredMesh {
    std::vector<Eigen::Vector3f> vertices;
    std::vector<Eigen::Vector3f> normals;
    std::vector<Eigen::Vector3f> colors;   // RGB [0,1]
    std::vector<uint32_t> indices;         // 三角形索引

    // 儲存為 PLY
    bool savePLY(const std::string& filename) const;

    // 儲存為 OBJ + MTL (不含頂點顏色，需要貼圖)
    bool saveOBJ(const std::string& filename) const;
};

class MarchingCubesExtractor {
public:
    ColoredMesh extract(const TSDFVolume& volume);

private:
    // 邊上插值 (位置 + 顏色)
    void interpolateEdge(
        const Eigen::Vector3f& p1, const Eigen::Vector3f& p2,
        const TSDFVoxelCompact& v1, const TSDFVoxelCompact& v2,
        Eigen::Vector3f& position,
        Eigen::Vector3f& color
    );
};
```

---

## 8. 攝影機視覺化 (OpenGL)

### 8.1 視錐結構

```
                    FOV 視錐 (Frustum)

        Near Plane (0.3m)         Far Plane (1.0m)
              ┌───┐                  ┌───────────┐
             ╱│   │╲                ╱│           │╲
            ╱ │   │ ╲              ╱ │           │ ╲
           ╱  │   │  ╲            ╱  │           │  ╲
          ╱   └───┘   ╲          ╱   └───────────┘   ╲
         ╱      │      ╲        ╱          │          ╲
        ╱       │       ╲      ╱           │           ╲
       ●────────┼────────────────────────────────────────
     Camera   光軸
     Position
```

### 8.2 視錐頂點計算

```cpp
struct CameraFrustum {
    // 8 個頂點: 近平面 4 個 + 遠平面 4 個
    std::array<Eigen::Vector3f, 8> corners;

    // 相機位置與方向
    Eigen::Vector3f position;
    Eigen::Matrix3f rotation;

    // 從 RealSense 內參計算
    static CameraFrustum fromIntrinsics(
        const rs2_intrinsics& intrinsics,
        float near_plane,    // 0.3m
        float far_plane,     // 1.0m
        const Eigen::Matrix4f& camera_pose
    ) {
        CameraFrustum frustum;

        // 從內參計算 FOV
        float fov_h = 2.0f * atan2f(intrinsics.width / 2.0f, intrinsics.fx);
        float fov_v = 2.0f * atan2f(intrinsics.height / 2.0f, intrinsics.fy);

        // 近平面半寬/半高
        float near_half_w = near_plane * tanf(fov_h / 2.0f);
        float near_half_h = near_plane * tanf(fov_v / 2.0f);

        // 遠平面半寬/半高
        float far_half_w = far_plane * tanf(fov_h / 2.0f);
        float far_half_h = far_plane * tanf(fov_v / 2.0f);

        // 相機座標系下的 8 個頂點 (右手座標系, Z 朝前)
        // Near plane: 0=TL, 1=TR, 2=BR, 3=BL
        Eigen::Vector3f corners_local[8] = {
            // Near plane
            {-near_half_w,  near_half_h, near_plane},  // 0: top-left
            { near_half_w,  near_half_h, near_plane},  // 1: top-right
            { near_half_w, -near_half_h, near_plane},  // 2: bottom-right
            {-near_half_w, -near_half_h, near_plane},  // 3: bottom-left
            // Far plane
            {-far_half_w,  far_half_h, far_plane},     // 4: top-left
            { far_half_w,  far_half_h, far_plane},     // 5: top-right
            { far_half_w, -far_half_h, far_plane},     // 6: bottom-right
            {-far_half_w, -far_half_h, far_plane},     // 7: bottom-left
        };

        // 轉換到世界座標
        Eigen::Matrix3f R = camera_pose.block<3,3>(0,0);
        Eigen::Vector3f t = camera_pose.block<3,1>(0,3);

        for (int i = 0; i < 8; i++) {
            frustum.corners[i] = R * corners_local[i] + t;
        }

        frustum.position = t;
        frustum.rotation = R;

        return frustum;
    }
};
```

### 8.3 OpenGL 繪製類別

```cpp
class CameraVisualizer {
public:
    struct VisualizerConfig {
        float frustum_near = 0.3f;       // 近平面距離
        float frustum_far = 1.0f;        // 遠平面距離
        float axis_length = 0.1f;        // 座標軸長度 (10cm)
        float line_width = 2.0f;         // 線條寬度

        // 顏色設定
        Eigen::Vector3f frustum_color = {0.0f, 1.0f, 1.0f};  // 青色
        Eigen::Vector3f axis_x_color = {1.0f, 0.0f, 0.0f};   // 紅
        Eigen::Vector3f axis_y_color = {0.0f, 1.0f, 0.0f};   // 綠
        Eigen::Vector3f axis_z_color = {0.0f, 0.0f, 1.0f};   // 藍
    };

    CameraVisualizer(const VisualizerConfig& config = VisualizerConfig());
    ~CameraVisualizer();

    // 初始化 OpenGL 資源
    void initialize();

    // 更新攝影機資料
    void updateCamera(
        const Eigen::Matrix4f& camera_pose,
        const rs2_intrinsics& intrinsics
    );

    // 繪製
    void render(const Eigen::Matrix4f& view, const Eigen::Matrix4f& projection);

private:
    VisualizerConfig config_;
    CameraFrustum frustum_;

    // OpenGL 資源
    GLuint vao_frustum_, vbo_frustum_;
    GLuint vao_axis_, vbo_axis_;
    GLuint shader_program_;

    void setupFrustumBuffers();
    void setupAxisBuffers();
    void createShaders();
};
```

### 8.4 視錐繪製實作

```cpp
void CameraVisualizer::setupFrustumBuffers() {
    // 視錐線段 (12 條邊 + 4 條從相機到近平面)
    // 總共 16 條線段 = 32 個頂點

    std::vector<float> vertices;
    vertices.reserve(32 * 6);  // 每頂點: x,y,z, r,g,b

    auto addLine = [&](const Eigen::Vector3f& p1, const Eigen::Vector3f& p2,
                       const Eigen::Vector3f& color) {
        vertices.insert(vertices.end(), {p1.x(), p1.y(), p1.z(), color.x(), color.y(), color.z()});
        vertices.insert(vertices.end(), {p2.x(), p2.y(), p2.z(), color.x(), color.y(), color.z()});
    };

    const auto& c = frustum_.corners;
    const auto& col = config_.frustum_color;

    // 近平面 4 條邊
    addLine(c[0], c[1], col);  // top
    addLine(c[1], c[2], col);  // right
    addLine(c[2], c[3], col);  // bottom
    addLine(c[3], c[0], col);  // left

    // 遠平面 4 條邊
    addLine(c[4], c[5], col);
    addLine(c[5], c[6], col);
    addLine(c[6], c[7], col);
    addLine(c[7], c[4], col);

    // 連接近遠平面的 4 條邊
    addLine(c[0], c[4], col);
    addLine(c[1], c[5], col);
    addLine(c[2], c[6], col);
    addLine(c[3], c[7], col);

    // 從相機位置到近平面 4 個角 (可選)
    addLine(frustum_.position, c[0], col);
    addLine(frustum_.position, c[1], col);
    addLine(frustum_.position, c[2], col);
    addLine(frustum_.position, c[3], col);

    glGenVertexArrays(1, &vao_frustum_);
    glGenBuffers(1, &vbo_frustum_);

    glBindVertexArray(vao_frustum_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_frustum_);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float),
                 vertices.data(), GL_DYNAMIC_DRAW);

    // Position attribute
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    // Color attribute
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                         (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
}
```

### 8.5 座標軸繪製

```cpp
void CameraVisualizer::setupAxisBuffers() {
    // 3 個軸 = 6 個頂點
    const Eigen::Vector3f& pos = frustum_.position;
    const Eigen::Matrix3f& R = frustum_.rotation;
    float len = config_.axis_length;

    Eigen::Vector3f x_end = pos + R.col(0) * len;  // X 軸 (右)
    Eigen::Vector3f y_end = pos + R.col(1) * len;  // Y 軸 (下, RealSense 座標系)
    Eigen::Vector3f z_end = pos + R.col(2) * len;  // Z 軸 (前)

    std::vector<float> vertices = {
        // X 軸 - 紅色
        pos.x(), pos.y(), pos.z(), 1.0f, 0.0f, 0.0f,
        x_end.x(), x_end.y(), x_end.z(), 1.0f, 0.0f, 0.0f,

        // Y 軸 - 綠色
        pos.x(), pos.y(), pos.z(), 0.0f, 1.0f, 0.0f,
        y_end.x(), y_end.y(), y_end.z(), 0.0f, 1.0f, 0.0f,

        // Z 軸 - 藍色
        pos.x(), pos.y(), pos.z(), 0.0f, 0.0f, 1.0f,
        z_end.x(), z_end.y(), z_end.z(), 0.0f, 0.0f, 1.0f,
    };

    glGenVertexArrays(1, &vao_axis_);
    glGenBuffers(1, &vbo_axis_);

    glBindVertexArray(vao_axis_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_axis_);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float),
                 vertices.data(), GL_DYNAMIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float),
                         (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
}
```

### 8.6 Shader

```glsl
// ===== Vertex Shader (camera_vis.vert) =====
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;

out vec3 vertexColor;

uniform mat4 view;
uniform mat4 projection;

void main() {
    gl_Position = projection * view * vec4(aPos, 1.0);
    vertexColor = aColor;
}

// ===== Fragment Shader (camera_vis.frag) =====
#version 330 core
in vec3 vertexColor;
out vec4 FragColor;

void main() {
    FragColor = vec4(vertexColor, 1.0);
}
```

### 8.7 繪製函數

```cpp
void CameraVisualizer::render(
    const Eigen::Matrix4f& view,
    const Eigen::Matrix4f& projection
) {
    glUseProgram(shader_program_);

    // 設定 uniform
    glUniformMatrix4fv(glGetUniformLocation(shader_program_, "view"),
                       1, GL_FALSE, view.data());
    glUniformMatrix4fv(glGetUniformLocation(shader_program_, "projection"),
                       1, GL_FALSE, projection.data());

    glLineWidth(config_.line_width);

    // 繪製視錐
    glBindVertexArray(vao_frustum_);
    glDrawArrays(GL_LINES, 0, 32);  // 16 條線 = 32 頂點

    // 繪製座標軸 (較粗)
    glLineWidth(config_.line_width * 2.0f);
    glBindVertexArray(vao_axis_);
    glDrawArrays(GL_LINES, 0, 6);   // 3 條線 = 6 頂點

    glBindVertexArray(0);
    glUseProgram(0);
}
```

### 8.8 多攝影機歷史軌跡

```cpp
class CameraTrajectoryVisualizer {
public:
    // 加入新的攝影機位姿
    void addPose(const Eigen::Matrix4f& pose) {
        poses_.push_back(pose);
        updateTrajectoryBuffer();
    }

    // 繪製所有歷史攝影機 + 軌跡線
    void render(const Eigen::Matrix4f& view, const Eigen::Matrix4f& projection);

    // 清除歷史
    void clear() { poses_.clear(); }

private:
    std::vector<Eigen::Matrix4f> poses_;
    GLuint vao_trajectory_, vbo_trajectory_;

    // 可選: 每 N 幀只顯示一個視錐，避免太密集
    int frustum_display_interval_ = 10;
};
```

### 8.9 視覺效果示意

```
                    3D 場景視圖

         ╱╲
        ╱  ╲         攝影機 3 (當前)
       ╱    ╲        ┌─────┐
      ╱      ╲      ╱│     │╲
     ╱   ○────╲────╱─┤  ◉  ├─╲──────► Z (藍)
    ╱    │     ╲  ╱  │     │  ╲
   ╱     │      ╲╱   └──┬──┘   ╲
              Y (綠)    │
              ↓        X (紅)
                      ↙

    ─────●─────●─────●═════◉
         1     2     3

    ● = 歷史攝影機位置
    ◉ = 當前攝影機位置
    ─ = 軌跡線
```

---

## 9. 實作順序

### Phase 1: RealSense 擷取 (1週)
- [ ] 實作 RealSenseCapture 類別
- [ ] 深度範圍過濾 (0.28m ~ 1.0m)
- [ ] RGB-Depth 對齊
- [ ] 驗證影像品質

### Phase 1.5: 攝影機視覺化 (0.5週)
- [ ] 實作 CameraFrustum 計算
- [ ] 實作 CameraVisualizer (視錐 + 座標軸)
- [ ] 實作多攝影機軌跡顯示
- [ ] 驗證視覺化正確性

### Phase 2: TSDF 基礎 (2週)
- [ ] 實作 TSDFVolume (無顏色)
- [ ] 實作單幀融合
- [ ] 實作基本 Marching Cubes
- [ ] 視覺化驗證 (先用固定位姿)

### Phase 3: 位姿追蹤 (2週)
- [ ] 實作 Point-to-Plane ICP
- [ ] 實作 Frame-to-Model 追蹤
- [ ] 多幀融合測試

### Phase 4: 顏色融合 (1週)
- [ ] 擴展體素支援顏色
- [ ] Marching Cubes 顏色插值
- [ ] 輸出帶顏色 PLY

### Phase 5: 優化與整合 (1週)
- [ ] OpenMP 並行化
- [ ] 即時預覽渲染
- [ ] 參數調校

---

## 10. 預期成果

| 指標 | 目標值 |
|------|--------|
| 重建精度 | < 3mm @0.5m |
| 處理速度 | > 10 fps (融合) |
| 網格提取 | < 2 秒 |
| 顏色品質 | 無明顯色差/模糊 |

```
輸入:                              輸出:
┌─────────────────────┐           ┌─────────────────────────┐
│ RealSense D435      │           │ Colored 3D Mesh         │
│ - 640×480 Depth     │  ──────►  │ - ~2mm 解析度           │
│ - 640×480 RGB       │           │ - RGB 頂點顏色          │
│ - 30fps             │           │ - PLY/OBJ 輸出          │
│ - 距離: 30cm ~ 1m   │           │                         │
└─────────────────────┘           └─────────────────────────┘
```
