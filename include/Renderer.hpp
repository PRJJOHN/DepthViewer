#pragma once

#include <glad/glad.h>
#include <vector>
#include <mutex>
#include <string>
#include <memory>
#include "CameraVisualizer.hpp"
#include "MeshRenderer.hpp"

struct PointCloudData {
    std::vector<float> vertices;
    std::vector<float> colors;
    std::mutex mtx;
    bool updated = false;
    size_t pointCount = 0;
};

class Renderer {
public:
    Renderer();
    ~Renderer();

    bool init();
    void cleanup();

    void render(int windowWidth, int windowHeight);
    void updatePointCloud(const std::vector<float>& vertices, const std::vector<float>& colors);

    // Camera controls
    void setRotation(float rotX, float rotY) { this->rotX = rotX; this->rotY = rotY; }
    void setZoom(float zoom) { this->zoom = zoom; }
    void setPan(float panX, float panY) { this->panX = panX; this->panY = panY; }
    void addRotation(float deltaX, float deltaY) { rotX += deltaX; rotY += deltaY; }
    void addZoom(float delta) { zoom += delta; zoom = std::max(-10.0f, std::min(zoom, -0.5f)); }
    void addPan(float deltaX, float deltaY) { panX += deltaX; panY += deltaY; }

    // Camera visualizer access
    CameraVisualizer& getCameraVisualizer() { return *cameraVisualizer_; }
    void setCameraVisualizerEnabled(bool enabled) { cameraVisualizerEnabled_ = enabled; }
    bool isCameraVisualizerEnabled() const { return cameraVisualizerEnabled_; }

    // Mesh renderer access
    MeshRenderer& getMeshRenderer() { return *meshRenderer_; }
    void setMeshEnabled(bool enabled) { meshEnabled_ = enabled; }
    bool isMeshEnabled() const { return meshEnabled_; }
    void setPointCloudEnabled(bool enabled) { pointCloudEnabled_ = enabled; }
    bool isPointCloudEnabled() const { return pointCloudEnabled_; }

private:
    GLuint shaderProgram = 0;
    GLuint VAO = 0;
    GLuint VBO_pos = 0;
    GLuint VBO_color = 0;
    GLint modelLoc = 0;
    GLint viewLoc = 0;
    GLint projLoc = 0;

    PointCloudData pointcloud;

    // Camera parameters
    float rotX = 0.0f;
    float rotY = 0.0f;
    float zoom = -2.0f;
    float panX = 0.0f;
    float panY = 0.0f;

    // Camera visualizer
    std::unique_ptr<CameraVisualizer> cameraVisualizer_;
    bool cameraVisualizerEnabled_ = true;

    // Mesh renderer
    std::unique_ptr<MeshRenderer> meshRenderer_;
    bool meshEnabled_ = true;
    bool pointCloudEnabled_ = true;

    bool loadShaders();
    void updateBuffers();
};
