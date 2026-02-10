#pragma once

#include <glad/glad.h>
#include "Math.hpp"
#include "MarchingCubes.hpp"

class MeshRenderer {
public:
    MeshRenderer();
    ~MeshRenderer();

    bool init();
    void cleanup();

    // Upload mesh data to GPU
    void uploadMesh(const TriangleMesh& mesh);

    // Render the mesh
    void render(const Mat4& model, const Mat4& view, const Mat4& projection);

    // Clear mesh
    void clear();

    bool hasMesh() const { return vertexCount_ > 0; }
    size_t triangleCount() const { return vertexCount_ / 3; }

    // Rendering options
    void setWireframe(bool enabled) { wireframe_ = enabled; }
    bool isWireframe() const { return wireframe_; }

private:
    GLuint shaderProgram_ = 0;
    GLuint vao_ = 0;
    GLuint vboPositions_ = 0;
    GLuint vboNormals_ = 0;
    GLuint vboColors_ = 0;
    GLuint ebo_ = 0;

    size_t vertexCount_ = 0;
    size_t indexCount_ = 0;

    bool wireframe_ = false;

    bool loadShaders();
};
