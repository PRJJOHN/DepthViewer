#include "Renderer.hpp"
#include "Math.hpp"
#include <iostream>
#include <fstream>
#include <sstream>

Renderer::Renderer() {
    cameraVisualizer_ = std::make_unique<CameraVisualizer>();
    meshRenderer_ = std::make_unique<MeshRenderer>();
}

Renderer::~Renderer() {
    cleanup();
}

static std::string ReadFile(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        std::cerr << "Failed to open file: " << filepath << std::endl;
        return "";
    }
    std::stringstream buffer;
    buffer << file.rdbuf();
    return buffer.str();
}

static GLuint CompileShader(GLenum type, const char* source) {
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint success;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetShaderInfoLog(shader, 512, nullptr, infoLog);
        std::cerr << "Shader compilation failed:\n" << infoLog << std::endl;
        return 0;
    }
    return shader;
}

static GLuint CreateShaderProgram(const char* vertexSource, const char* fragmentSource) {
    GLuint vertexShader = CompileShader(GL_VERTEX_SHADER, vertexSource);
    GLuint fragmentShader = CompileShader(GL_FRAGMENT_SHADER, fragmentSource);

    if (vertexShader == 0 || fragmentShader == 0) {
        return 0;
    }

    GLuint program = glCreateProgram();
    glAttachShader(program, vertexShader);
    glAttachShader(program, fragmentShader);
    glLinkProgram(program);

    GLint success;
    glGetProgramiv(program, GL_LINK_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetProgramInfoLog(program, 512, nullptr, infoLog);
        std::cerr << "Shader program linking failed:\n" << infoLog << std::endl;
        return 0;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    return program;
}

bool Renderer::init() {
    std::cout << "Initializing renderer..." << std::endl;

    if (!loadShaders()) {
        return false;
    }

    // Get uniform locations
    modelLoc = glGetUniformLocation(shaderProgram, "model");
    viewLoc = glGetUniformLocation(shaderProgram, "view");
    projLoc = glGetUniformLocation(shaderProgram, "projection");

    // Create VAO and VBOs
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO_pos);
    glGenBuffers(1, &VBO_color);

    glBindVertexArray(VAO);

    // Position VBO
    glBindBuffer(GL_ARRAY_BUFFER, VBO_pos);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(0);

    // Color VBO
    glBindBuffer(GL_ARRAY_BUFFER, VBO_color);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);

    glBindVertexArray(0);

    // OpenGL settings
    glEnable(GL_DEPTH_TEST);
    glPointSize(2.0f);
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);

    // Initialize camera visualizer
    if (cameraVisualizer_ && !cameraVisualizer_->init()) {
        std::cerr << "Warning: Failed to initialize camera visualizer" << std::endl;
    }

    // Initialize mesh renderer
    if (meshRenderer_ && !meshRenderer_->init()) {
        std::cerr << "Warning: Failed to initialize mesh renderer" << std::endl;
    }

    std::cout << "Renderer initialized successfully!" << std::endl;
    return true;
}

void Renderer::cleanup() {
    if (cameraVisualizer_) {
        cameraVisualizer_->cleanup();
    }
    if (meshRenderer_) {
        meshRenderer_->cleanup();
    }
    if (VAO) {
        glDeleteVertexArrays(1, &VAO);
        VAO = 0;
    }
    if (VBO_pos) {
        glDeleteBuffers(1, &VBO_pos);
        VBO_pos = 0;
    }
    if (VBO_color) {
        glDeleteBuffers(1, &VBO_color);
        VBO_color = 0;
    }
    if (shaderProgram) {
        glDeleteProgram(shaderProgram);
        shaderProgram = 0;
    }
}

bool Renderer::loadShaders() {
    std::string vertexShaderSource = ReadFile("shaders/pointcloud.vert");
    std::string fragmentShaderSource = ReadFile("shaders/pointcloud.frag");

    if (vertexShaderSource.empty() || fragmentShaderSource.empty()) {
        std::cerr << "Failed to load shader files!" << std::endl;
        return false;
    }

    shaderProgram = CreateShaderProgram(vertexShaderSource.c_str(), fragmentShaderSource.c_str());
    if (shaderProgram == 0) {
        std::cerr << "Failed to create shader program!" << std::endl;
        return false;
    }

    return true;
}

void Renderer::updatePointCloud(const std::vector<float>& vertices, const std::vector<float>& colors) {
    std::lock_guard<std::mutex> lock(pointcloud.mtx);
    pointcloud.vertices = vertices;
    pointcloud.colors = colors;
    pointcloud.pointCount = vertices.size() / 3;
    pointcloud.updated = true;
}

void Renderer::updateBuffers() {
    std::lock_guard<std::mutex> lock(pointcloud.mtx);

    if (!pointcloud.updated || pointcloud.vertices.empty()) {
        return;
    }

    // Update position buffer
    glBindBuffer(GL_ARRAY_BUFFER, VBO_pos);
    glBufferData(GL_ARRAY_BUFFER, pointcloud.vertices.size() * sizeof(float),
                 pointcloud.vertices.data(), GL_DYNAMIC_DRAW);

    // Update color buffer
    glBindBuffer(GL_ARRAY_BUFFER, VBO_color);
    glBufferData(GL_ARRAY_BUFFER, pointcloud.colors.size() * sizeof(float),
                 pointcloud.colors.data(), GL_DYNAMIC_DRAW);

    pointcloud.updated = false;
}

void Renderer::render(int windowWidth, int windowHeight) {
    glViewport(0, 0, windowWidth, windowHeight);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Create transformation matrices (shared by point cloud and camera visualizer)
    Mat4 model = Mat4::rotateY(rotY * M_PI / 180.0f) * Mat4::rotateX(rotX * M_PI / 180.0f);
    Mat4 view = Mat4::translate(panX, panY, zoom);
    Mat4 projection = Mat4::perspective(45.0f * M_PI / 180.0f,
                                        (float)windowWidth / (float)windowHeight,
                                        0.1f, 100.0f);

    // Draw point cloud
    if (pointCloudEnabled_ && shaderProgram != 0 && pointcloud.pointCount > 0) {
        // Update buffers if needed
        updateBuffers();

        glUseProgram(shaderProgram);

        // Set uniforms
        glUniformMatrix4fv(modelLoc, 1, GL_FALSE, model.m);
        glUniformMatrix4fv(viewLoc, 1, GL_FALSE, view.m);
        glUniformMatrix4fv(projLoc, 1, GL_FALSE, projection.m);

        // Draw points
        glBindVertexArray(VAO);
        glDrawArrays(GL_POINTS, 0, pointcloud.pointCount);
        glBindVertexArray(0);
    }

    // Draw mesh
    if (meshEnabled_ && meshRenderer_ && meshRenderer_->hasMesh()) {
        meshRenderer_->render(model, view, projection);
    }

    // Draw camera visualizer (same transforms as point cloud)
    if (cameraVisualizerEnabled_ && cameraVisualizer_) {
        cameraVisualizer_->render(model, view, projection);
    }
}
