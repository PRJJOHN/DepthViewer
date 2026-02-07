#pragma once

#include <glad/glad.h>
#include <librealsense2/rs.hpp>
#include <vector>
#include <array>
#include "Math.hpp"

struct CameraFrustum {
    // 8 corners: near plane (0-3) + far plane (4-7)
    std::array<Vec3, 8> corners;
    Vec3 position;
    Mat4 pose;

    // Calculate frustum corners from RealSense intrinsics
    static CameraFrustum fromIntrinsics(
        const rs2_intrinsics& intrinsics,
        float nearPlane,
        float farPlane,
        const Mat4& cameraPose
    );
};

class CameraVisualizer {
public:
    struct Config {
        float frustumNear = 0.1f;    // Match point cloud min depth
        float frustumFar = 3.0f;     // Show more of the viewing frustum
        float axisLength = 0.05f;    // 5cm axes
        float lineWidth = 2.0f;

        // Colors (RGB)
        Vec3 frustumColor = {0.0f, 1.0f, 1.0f};   // Cyan
        Vec3 axisXColor = {1.0f, 0.0f, 0.0f};     // Red
        Vec3 axisYColor = {0.0f, 1.0f, 0.0f};     // Green
        Vec3 axisZColor = {0.0f, 0.0f, 1.0f};     // Blue
        Vec3 trajectoryColor = {1.0f, 1.0f, 0.0f}; // Yellow
    };

    CameraVisualizer(const Config& config = Config());
    ~CameraVisualizer();

    bool init();
    void cleanup();

    // Update current camera pose
    void updateCamera(const Mat4& cameraPose, const rs2_intrinsics& intrinsics);

    // Add pose to trajectory history
    void addPoseToTrajectory(const Mat4& pose);

    // Clear trajectory
    void clearTrajectory();

    // Render frustum, axes and trajectory
    void render(const Mat4& model, const Mat4& view, const Mat4& projection);

    // Setters
    void setConfig(const Config& config) { config_ = config; }
    void setFrustumVisible(bool visible) { showFrustum_ = visible; }
    void setAxesVisible(bool visible) { showAxes_ = visible; }
    void setTrajectoryVisible(bool visible) { showTrajectory_ = visible; }

private:
    Config config_;
    CameraFrustum currentFrustum_;
    std::vector<Mat4> trajectoryPoses_;

    // OpenGL resources
    GLuint shaderProgram_ = 0;
    GLuint vaoFrustum_ = 0;
    GLuint vboFrustum_ = 0;
    GLuint vaoAxes_ = 0;
    GLuint vboAxes_ = 0;
    GLuint vaoTrajectory_ = 0;
    GLuint vboTrajectory_ = 0;

    // Visibility flags
    bool showFrustum_ = true;
    bool showAxes_ = true;
    bool showTrajectory_ = true;

    // Vertex counts
    int frustumVertexCount_ = 0;
    int axesVertexCount_ = 0;
    int trajectoryVertexCount_ = 0;

    bool loadShaders();
    void updateFrustumBuffer();
    void updateAxesBuffer();
    void updateTrajectoryBuffer();
};
