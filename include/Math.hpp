#pragma once

#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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
};
