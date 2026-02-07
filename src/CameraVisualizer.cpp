#include "CameraVisualizer.hpp"
#include <cmath>
#include <iostream>

// Shader sources - same transform as point cloud shader
static const char* vertexShaderSource = R"(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;

out vec3 vertexColor;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

void main() {
    gl_Position = projection * view * model * vec4(aPos, 1.0);
    vertexColor = aColor;
}
)";

static const char* fragmentShaderSource = R"(
#version 330 core
in vec3 vertexColor;
out vec4 FragColor;

void main() {
    FragColor = vec4(vertexColor, 1.0);
}
)";

// CameraFrustum implementation
CameraFrustum CameraFrustum::fromIntrinsics(
    const rs2_intrinsics& intrinsics,
    float nearPlane,
    float farPlane,
    const Mat4& cameraPose
) {
    CameraFrustum frustum;

    // Calculate FOV from intrinsics
    float fovH = 2.0f * std::atan2(intrinsics.width / 2.0f, intrinsics.fx);
    float fovV = 2.0f * std::atan2(intrinsics.height / 2.0f, intrinsics.fy);

    // Near plane half dimensions
    float nearHalfW = nearPlane * std::tan(fovH / 2.0f);
    float nearHalfH = nearPlane * std::tan(fovV / 2.0f);

    // Far plane half dimensions
    float farHalfW = farPlane * std::tan(fovH / 2.0f);
    float farHalfH = farPlane * std::tan(fovV / 2.0f);

    // Local corners (camera coordinate system: Z forward, X right, Y down)
    Vec3 cornersLocal[8] = {
        // Near plane: TL, TR, BR, BL
        Vec3(-nearHalfW, -nearHalfH, nearPlane),  // 0: top-left
        Vec3( nearHalfW, -nearHalfH, nearPlane),  // 1: top-right
        Vec3( nearHalfW,  nearHalfH, nearPlane),  // 2: bottom-right
        Vec3(-nearHalfW,  nearHalfH, nearPlane),  // 3: bottom-left
        // Far plane: TL, TR, BR, BL
        Vec3(-farHalfW, -farHalfH, farPlane),     // 4: top-left
        Vec3( farHalfW, -farHalfH, farPlane),     // 5: top-right
        Vec3( farHalfW,  farHalfH, farPlane),     // 6: bottom-right
        Vec3(-farHalfW,  farHalfH, farPlane),     // 7: bottom-left
    };

    // Transform to world coordinates
    for (int i = 0; i < 8; i++) {
        frustum.corners[i] = cameraPose.transformPoint(cornersLocal[i]);
    }

    frustum.position = cameraPose.getTranslation();
    frustum.pose = cameraPose;

    return frustum;
}

// CameraVisualizer implementation
CameraVisualizer::CameraVisualizer(const Config& config)
    : config_(config) {
}

CameraVisualizer::~CameraVisualizer() {
    cleanup();
}

bool CameraVisualizer::init() {
    if (!loadShaders()) {
        std::cerr << "Failed to load camera visualizer shaders" << std::endl;
        return false;
    }

    // Create VAOs and VBOs
    glGenVertexArrays(1, &vaoFrustum_);
    glGenBuffers(1, &vboFrustum_);

    glGenVertexArrays(1, &vaoAxes_);
    glGenBuffers(1, &vboAxes_);

    glGenVertexArrays(1, &vaoTrajectory_);
    glGenBuffers(1, &vboTrajectory_);

    return true;
}

void CameraVisualizer::cleanup() {
    if (vboFrustum_) glDeleteBuffers(1, &vboFrustum_);
    if (vaoFrustum_) glDeleteVertexArrays(1, &vaoFrustum_);
    if (vboAxes_) glDeleteBuffers(1, &vboAxes_);
    if (vaoAxes_) glDeleteVertexArrays(1, &vaoAxes_);
    if (vboTrajectory_) glDeleteBuffers(1, &vboTrajectory_);
    if (vaoTrajectory_) glDeleteVertexArrays(1, &vaoTrajectory_);
    if (shaderProgram_) glDeleteProgram(shaderProgram_);

    vboFrustum_ = vaoFrustum_ = 0;
    vboAxes_ = vaoAxes_ = 0;
    vboTrajectory_ = vaoTrajectory_ = 0;
    shaderProgram_ = 0;
}

bool CameraVisualizer::loadShaders() {
    // Compile vertex shader
    GLuint vertexShader = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vertexShader, 1, &vertexShaderSource, nullptr);
    glCompileShader(vertexShader);

    GLint success;
    glGetShaderiv(vertexShader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetShaderInfoLog(vertexShader, 512, nullptr, infoLog);
        std::cerr << "Vertex shader compilation failed: " << infoLog << std::endl;
        return false;
    }

    // Compile fragment shader
    GLuint fragmentShader = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fragmentShader, 1, &fragmentShaderSource, nullptr);
    glCompileShader(fragmentShader);

    glGetShaderiv(fragmentShader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetShaderInfoLog(fragmentShader, 512, nullptr, infoLog);
        std::cerr << "Fragment shader compilation failed: " << infoLog << std::endl;
        return false;
    }

    // Link program
    shaderProgram_ = glCreateProgram();
    glAttachShader(shaderProgram_, vertexShader);
    glAttachShader(shaderProgram_, fragmentShader);
    glLinkProgram(shaderProgram_);

    glGetProgramiv(shaderProgram_, GL_LINK_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetProgramInfoLog(shaderProgram_, 512, nullptr, infoLog);
        std::cerr << "Shader program linking failed: " << infoLog << std::endl;
        return false;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    return true;
}

void CameraVisualizer::updateCamera(const Mat4& cameraPose, const rs2_intrinsics& intrinsics) {
    currentFrustum_ = CameraFrustum::fromIntrinsics(
        intrinsics,
        config_.frustumNear,
        config_.frustumFar,
        cameraPose
    );

    updateFrustumBuffer();
    updateAxesBuffer();
}

void CameraVisualizer::addPoseToTrajectory(const Mat4& pose) {
    trajectoryPoses_.push_back(pose);
    updateTrajectoryBuffer();
}

void CameraVisualizer::clearTrajectory() {
    trajectoryPoses_.clear();
    trajectoryVertexCount_ = 0;
}

void CameraVisualizer::updateFrustumBuffer() {
    std::vector<float> vertices;
    vertices.reserve(32 * 6);  // 16 lines * 2 vertices * 6 floats

    auto addLine = [&](const Vec3& p1, const Vec3& p2, const Vec3& color) {
        vertices.insert(vertices.end(), {p1.x, p1.y, p1.z, color.x, color.y, color.z});
        vertices.insert(vertices.end(), {p2.x, p2.y, p2.z, color.x, color.y, color.z});
    };

    const auto& c = currentFrustum_.corners;
    const auto& col = config_.frustumColor;

    // Near plane edges
    addLine(c[0], c[1], col);
    addLine(c[1], c[2], col);
    addLine(c[2], c[3], col);
    addLine(c[3], c[0], col);

    // Far plane edges
    addLine(c[4], c[5], col);
    addLine(c[5], c[6], col);
    addLine(c[6], c[7], col);
    addLine(c[7], c[4], col);

    // Connecting edges (near to far)
    addLine(c[0], c[4], col);
    addLine(c[1], c[5], col);
    addLine(c[2], c[6], col);
    addLine(c[3], c[7], col);

    // Lines from camera position to near plane corners
    const Vec3& pos = currentFrustum_.position;
    addLine(pos, c[0], col);
    addLine(pos, c[1], col);
    addLine(pos, c[2], col);
    addLine(pos, c[3], col);

    frustumVertexCount_ = static_cast<int>(vertices.size() / 6);

    glBindVertexArray(vaoFrustum_);
    glBindBuffer(GL_ARRAY_BUFFER, vboFrustum_);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_DYNAMIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
}

void CameraVisualizer::updateAxesBuffer() {
    const Vec3& pos = currentFrustum_.position;
    const Mat4& pose = currentFrustum_.pose;
    float len = config_.axisLength;

    // Get axis directions from pose matrix
    Vec3 xAxis = pose.getColumn(0) * len;
    Vec3 yAxis = pose.getColumn(1) * len;
    Vec3 zAxis = pose.getColumn(2) * len;

    Vec3 xEnd = pos + xAxis;
    Vec3 yEnd = pos + yAxis;
    Vec3 zEnd = pos + zAxis;

    std::vector<float> vertices = {
        // X axis - Red
        pos.x, pos.y, pos.z, config_.axisXColor.x, config_.axisXColor.y, config_.axisXColor.z,
        xEnd.x, xEnd.y, xEnd.z, config_.axisXColor.x, config_.axisXColor.y, config_.axisXColor.z,
        // Y axis - Green
        pos.x, pos.y, pos.z, config_.axisYColor.x, config_.axisYColor.y, config_.axisYColor.z,
        yEnd.x, yEnd.y, yEnd.z, config_.axisYColor.x, config_.axisYColor.y, config_.axisYColor.z,
        // Z axis - Blue
        pos.x, pos.y, pos.z, config_.axisZColor.x, config_.axisZColor.y, config_.axisZColor.z,
        zEnd.x, zEnd.y, zEnd.z, config_.axisZColor.x, config_.axisZColor.y, config_.axisZColor.z,
    };

    axesVertexCount_ = 6;

    glBindVertexArray(vaoAxes_);
    glBindBuffer(GL_ARRAY_BUFFER, vboAxes_);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_DYNAMIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
}

void CameraVisualizer::updateTrajectoryBuffer() {
    if (trajectoryPoses_.size() < 2) {
        trajectoryVertexCount_ = 0;
        return;
    }

    std::vector<float> vertices;
    vertices.reserve((trajectoryPoses_.size() - 1) * 2 * 6);

    const Vec3& col = config_.trajectoryColor;

    for (size_t i = 0; i < trajectoryPoses_.size() - 1; i++) {
        Vec3 p1 = trajectoryPoses_[i].getTranslation();
        Vec3 p2 = trajectoryPoses_[i + 1].getTranslation();

        vertices.insert(vertices.end(), {p1.x, p1.y, p1.z, col.x, col.y, col.z});
        vertices.insert(vertices.end(), {p2.x, p2.y, p2.z, col.x, col.y, col.z});
    }

    trajectoryVertexCount_ = static_cast<int>(vertices.size() / 6);

    glBindVertexArray(vaoTrajectory_);
    glBindBuffer(GL_ARRAY_BUFFER, vboTrajectory_);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(), GL_DYNAMIC_DRAW);

    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);
}

void CameraVisualizer::render(const Mat4& model, const Mat4& view, const Mat4& projection) {
    glUseProgram(shaderProgram_);

    // Set uniforms - same as point cloud shader
    GLint modelLoc = glGetUniformLocation(shaderProgram_, "model");
    GLint viewLoc = glGetUniformLocation(shaderProgram_, "view");
    GLint projLoc = glGetUniformLocation(shaderProgram_, "projection");
    glUniformMatrix4fv(modelLoc, 1, GL_FALSE, model.m);
    glUniformMatrix4fv(viewLoc, 1, GL_FALSE, view.m);
    glUniformMatrix4fv(projLoc, 1, GL_FALSE, projection.m);

    // Enable line smoothing
    glEnable(GL_LINE_SMOOTH);
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);

    // Draw trajectory
    if (showTrajectory_ && trajectoryVertexCount_ > 0) {
        glLineWidth(config_.lineWidth);
        glBindVertexArray(vaoTrajectory_);
        glDrawArrays(GL_LINES, 0, trajectoryVertexCount_);
    }

    // Draw frustum
    if (showFrustum_ && frustumVertexCount_ > 0) {
        glLineWidth(config_.lineWidth);
        glBindVertexArray(vaoFrustum_);
        glDrawArrays(GL_LINES, 0, frustumVertexCount_);
    }

    // Draw axes (thicker lines)
    if (showAxes_ && axesVertexCount_ > 0) {
        glLineWidth(config_.lineWidth * 2.0f);
        glBindVertexArray(vaoAxes_);
        glDrawArrays(GL_LINES, 0, axesVertexCount_);
    }

    glBindVertexArray(0);
    glUseProgram(0);
    glDisable(GL_LINE_SMOOTH);
}
