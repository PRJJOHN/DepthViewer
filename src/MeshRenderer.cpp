#include "MeshRenderer.hpp"
#include <iostream>
#include <vector>

static const char* meshVertexShader = R"(
#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;

out vec3 FragPos;
out vec3 Normal;
out vec3 VertexColor;

uniform mat4 model;
uniform mat4 view;
uniform mat4 projection;

void main() {
    FragPos = vec3(model * vec4(aPos, 1.0));
    Normal = mat3(transpose(inverse(model))) * aNormal;
    VertexColor = aColor;
    gl_Position = projection * view * model * vec4(aPos, 1.0);
}
)";

static const char* meshFragmentShader = R"(
#version 330 core
in vec3 FragPos;
in vec3 Normal;
in vec3 VertexColor;

out vec4 FragColor;

uniform vec3 lightPos;
uniform vec3 viewPos;

void main() {
    // Ambient
    float ambientStrength = 0.3;
    vec3 ambient = ambientStrength * VertexColor;

    // Diffuse
    vec3 norm = normalize(Normal);
    vec3 lightDir = normalize(lightPos - FragPos);
    float diff = max(dot(norm, lightDir), 0.0);
    vec3 diffuse = diff * VertexColor;

    // Specular
    float specularStrength = 0.2;
    vec3 viewDir = normalize(viewPos - FragPos);
    vec3 reflectDir = reflect(-lightDir, norm);
    float spec = pow(max(dot(viewDir, reflectDir), 0.0), 32);
    vec3 specular = specularStrength * spec * vec3(1.0);

    vec3 result = ambient + diffuse + specular;
    FragColor = vec4(result, 1.0);
}
)";

MeshRenderer::MeshRenderer() = default;

MeshRenderer::~MeshRenderer() {
    cleanup();
}

bool MeshRenderer::init() {
    if (!loadShaders()) {
        std::cerr << "Failed to load mesh shaders" << std::endl;
        return false;
    }

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vboPositions_);
    glGenBuffers(1, &vboNormals_);
    glGenBuffers(1, &vboColors_);
    glGenBuffers(1, &ebo_);

    return true;
}

void MeshRenderer::cleanup() {
    if (vboPositions_) glDeleteBuffers(1, &vboPositions_);
    if (vboNormals_) glDeleteBuffers(1, &vboNormals_);
    if (vboColors_) glDeleteBuffers(1, &vboColors_);
    if (ebo_) glDeleteBuffers(1, &ebo_);
    if (vao_) glDeleteVertexArrays(1, &vao_);
    if (shaderProgram_) glDeleteProgram(shaderProgram_);

    vboPositions_ = vboNormals_ = vboColors_ = ebo_ = vao_ = shaderProgram_ = 0;
    vertexCount_ = indexCount_ = 0;
}

bool MeshRenderer::loadShaders() {
    GLuint vertexShader = glCreateShader(GL_VERTEX_SHADER);
    glShaderSource(vertexShader, 1, &meshVertexShader, nullptr);
    glCompileShader(vertexShader);

    GLint success;
    glGetShaderiv(vertexShader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetShaderInfoLog(vertexShader, 512, nullptr, infoLog);
        std::cerr << "Mesh vertex shader error: " << infoLog << std::endl;
        return false;
    }

    GLuint fragmentShader = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(fragmentShader, 1, &meshFragmentShader, nullptr);
    glCompileShader(fragmentShader);

    glGetShaderiv(fragmentShader, GL_COMPILE_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetShaderInfoLog(fragmentShader, 512, nullptr, infoLog);
        std::cerr << "Mesh fragment shader error: " << infoLog << std::endl;
        return false;
    }

    shaderProgram_ = glCreateProgram();
    glAttachShader(shaderProgram_, vertexShader);
    glAttachShader(shaderProgram_, fragmentShader);
    glLinkProgram(shaderProgram_);

    glGetProgramiv(shaderProgram_, GL_LINK_STATUS, &success);
    if (!success) {
        char infoLog[512];
        glGetProgramInfoLog(shaderProgram_, 512, nullptr, infoLog);
        std::cerr << "Mesh shader link error: " << infoLog << std::endl;
        return false;
    }

    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    return true;
}

void MeshRenderer::uploadMesh(const TriangleMesh& mesh) {
    if (mesh.vertices.empty()) {
        clear();
        return;
    }

    // Separate vertex attributes
    std::vector<float> positions;
    std::vector<float> normals;
    std::vector<float> colors;

    positions.reserve(mesh.vertices.size() * 3);
    normals.reserve(mesh.vertices.size() * 3);
    colors.reserve(mesh.vertices.size() * 3);

    for (const auto& v : mesh.vertices) {
        positions.push_back(v.position.x);
        positions.push_back(v.position.y);
        positions.push_back(v.position.z);

        normals.push_back(v.normal.x);
        normals.push_back(v.normal.y);
        normals.push_back(v.normal.z);

        colors.push_back(v.color.x);
        colors.push_back(v.color.y);
        colors.push_back(v.color.z);
    }

    glBindVertexArray(vao_);

    // Positions
    glBindBuffer(GL_ARRAY_BUFFER, vboPositions_);
    glBufferData(GL_ARRAY_BUFFER, positions.size() * sizeof(float), positions.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
    glEnableVertexAttribArray(0);

    // Normals
    glBindBuffer(GL_ARRAY_BUFFER, vboNormals_);
    glBufferData(GL_ARRAY_BUFFER, normals.size() * sizeof(float), normals.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
    glEnableVertexAttribArray(1);

    // Colors
    glBindBuffer(GL_ARRAY_BUFFER, vboColors_);
    glBufferData(GL_ARRAY_BUFFER, colors.size() * sizeof(float), colors.data(), GL_STATIC_DRAW);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
    glEnableVertexAttribArray(2);

    // Indices
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.indices.size() * sizeof(uint32_t), mesh.indices.data(), GL_STATIC_DRAW);

    glBindVertexArray(0);

    vertexCount_ = mesh.vertices.size();
    indexCount_ = mesh.indices.size();

    std::cout << "Mesh uploaded: " << vertexCount_ << " vertices, " << indexCount_ / 3 << " triangles" << std::endl;
}

void MeshRenderer::clear() {
    vertexCount_ = 0;
    indexCount_ = 0;
}

void MeshRenderer::render(const Mat4& model, const Mat4& view, const Mat4& projection) {
    if (indexCount_ == 0) return;

    glUseProgram(shaderProgram_);

    // Set uniforms
    glUniformMatrix4fv(glGetUniformLocation(shaderProgram_, "model"), 1, GL_FALSE, model.m);
    glUniformMatrix4fv(glGetUniformLocation(shaderProgram_, "view"), 1, GL_FALSE, view.m);
    glUniformMatrix4fv(glGetUniformLocation(shaderProgram_, "projection"), 1, GL_FALSE, projection.m);

    // Light position (above and in front)
    glUniform3f(glGetUniformLocation(shaderProgram_, "lightPos"), 0.0f, -2.0f, -2.0f);
    glUniform3f(glGetUniformLocation(shaderProgram_, "viewPos"), 0.0f, 0.0f, -2.0f);

    if (wireframe_) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    }

    glBindVertexArray(vao_);
    glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(indexCount_), GL_UNSIGNED_INT, nullptr);
    glBindVertexArray(0);

    if (wireframe_) {
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }

    glUseProgram(0);
}
