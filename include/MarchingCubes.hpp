#pragma once

#include <vector>
#include "Math.hpp"
#include "TSDFVolume.hpp"

struct MeshVertex {
    Vec3 position;
    Vec3 normal;
    Vec3 color;
};

struct TriangleMesh {
    std::vector<MeshVertex> vertices;
    std::vector<uint32_t> indices;

    void clear() {
        vertices.clear();
        indices.clear();
    }

    bool empty() const { return vertices.empty(); }
    size_t triangleCount() const { return indices.size() / 3; }
};

class MarchingCubes {
public:
    MarchingCubes() = default;

    // Extract mesh from TSDF volume
    TriangleMesh extract(const TSDFVolume& volume, float isoLevel = 0.0f);

private:
    // Edge table and triangle table for marching cubes
    static const int edgeTable[256];
    static const int triTable[256][16];

    // Interpolate vertex position and color along edge
    MeshVertex interpolateVertex(
        const Vec3& p1, const Vec3& p2,
        float v1, float v2,
        const TSDFVoxel& vox1, const TSDFVoxel& vox2,
        float isoLevel
    );

    // Compute normal from gradient
    Vec3 computeNormal(const TSDFVolume& volume, const Vec3& worldPos);
};
