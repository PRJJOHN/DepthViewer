#pragma once

#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct Vec3 {
    float x, y, z;

    Vec3() : x(0), y(0), z(0) {}
    Vec3(float x, float y, float z) : x(x), y(y), z(z) {}

    Vec3 operator+(const Vec3& other) const {
        return Vec3(x + other.x, y + other.y, z + other.z);
    }

    Vec3 operator-(const Vec3& other) const {
        return Vec3(x - other.x, y - other.y, z - other.z);
    }

    Vec3 operator*(float scalar) const {
        return Vec3(x * scalar, y * scalar, z * scalar);
    }

    float dot(const Vec3& other) const {
        return x * other.x + y * other.y + z * other.z;
    }

    Vec3 cross(const Vec3& other) const {
        return Vec3(
            y * other.z - z * other.y,
            z * other.x - x * other.z,
            x * other.y - y * other.x
        );
    }

    float length() const {
        return std::sqrt(x * x + y * y + z * z);
    }

    Vec3 normalized() const {
        float len = length();
        if (len > 0) return Vec3(x / len, y / len, z / len);
        return Vec3();
    }
};

struct Mat4 {
    float m[16];

    Mat4() { for (int i = 0; i < 16; i++) m[i] = 0; }

    static Mat4 identity() {
        Mat4 mat;
        mat.m[0] = mat.m[5] = mat.m[10] = mat.m[15] = 1.0f;
        return mat;
    }

    static Mat4 perspective(float fov, float aspect, float nearPlane, float farPlane) {
        Mat4 mat;
        float tanHalfFov = tan(fov / 2.0f);
        mat.m[0] = 1.0f / (aspect * tanHalfFov);
        mat.m[5] = 1.0f / tanHalfFov;
        mat.m[10] = -(farPlane + nearPlane) / (farPlane - nearPlane);
        mat.m[11] = -1.0f;
        mat.m[14] = -(2.0f * farPlane * nearPlane) / (farPlane - nearPlane);
        return mat;
    }

    static Mat4 translate(float x, float y, float z) {
        Mat4 mat = identity();
        mat.m[12] = x;
        mat.m[13] = y;
        mat.m[14] = z;
        return mat;
    }

    static Mat4 rotateX(float angle) {
        Mat4 mat = identity();
        float c = cos(angle);
        float s = sin(angle);
        mat.m[5] = c;
        mat.m[6] = s;
        mat.m[9] = -s;
        mat.m[10] = c;
        return mat;
    }

    static Mat4 rotateY(float angle) {
        Mat4 mat = identity();
        float c = cos(angle);
        float s = sin(angle);
        mat.m[0] = c;
        mat.m[2] = -s;
        mat.m[8] = s;
        mat.m[10] = c;
        return mat;
    }

    Mat4 operator*(const Mat4& other) const {
        Mat4 result;
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 4; j++) {
                result.m[i * 4 + j] = 0;
                for (int k = 0; k < 4; k++) {
                    result.m[i * 4 + j] += m[i * 4 + k] * other.m[k * 4 + j];
                }
            }
        }
        return result;
    }

    // Transform a Vec3 point (assumes w=1)
    Vec3 transformPoint(const Vec3& v) const {
        float x = m[0] * v.x + m[4] * v.y + m[8] * v.z + m[12];
        float y = m[1] * v.x + m[5] * v.y + m[9] * v.z + m[13];
        float z = m[2] * v.x + m[6] * v.y + m[10] * v.z + m[14];
        return Vec3(x, y, z);
    }

    // Transform a Vec3 direction (ignores translation)
    Vec3 transformDirection(const Vec3& v) const {
        float x = m[0] * v.x + m[4] * v.y + m[8] * v.z;
        float y = m[1] * v.x + m[5] * v.y + m[9] * v.z;
        float z = m[2] * v.x + m[6] * v.y + m[10] * v.z;
        return Vec3(x, y, z);
    }

    // Get translation component
    Vec3 getTranslation() const {
        return Vec3(m[12], m[13], m[14]);
    }

    // Get column as direction vector
    Vec3 getColumn(int col) const {
        return Vec3(m[col * 4], m[col * 4 + 1], m[col * 4 + 2]);
    }

    // Inverse for rigid body transforms (rotation + translation only)
    // Fast inversion assuming orthonormal rotation matrix
    Mat4 inverse() const {
        Mat4 inv;
        // Transpose rotation part (3x3)
        inv.m[0] = m[0]; inv.m[4] = m[1]; inv.m[8]  = m[2];
        inv.m[1] = m[4]; inv.m[5] = m[5]; inv.m[9]  = m[6];
        inv.m[2] = m[8]; inv.m[6] = m[9]; inv.m[10] = m[10];

        // Transform translation by transposed rotation
        inv.m[12] = -(m[0] * m[12] + m[4] * m[13] + m[8]  * m[14]);
        inv.m[13] = -(m[1] * m[12] + m[5] * m[13] + m[9]  * m[14]);
        inv.m[14] = -(m[2] * m[12] + m[6] * m[13] + m[10] * m[14]);

        inv.m[3] = 0; inv.m[7] = 0; inv.m[11] = 0; inv.m[15] = 1;
        return inv;
    }
};
