#pragma once

#include <vector>
#include <cstdint>
#include <algorithm>
#include "Math.hpp"

// Compact voxel structure (8 bytes)
struct TSDFVoxel {
    int16_t tsdf;       // Fixed point: [-32767, 32767] maps to [-1, 1]
    uint16_t weight;    // Fusion weight
    uint8_t r, g, b;    // RGB color
    uint8_t colorWeight;

    TSDFVoxel() : tsdf(32767), weight(0), r(0), g(0), b(0), colorWeight(0) {}

    // Convert to/from float
    float getTSDF() const { return tsdf / 32767.0f; }
    void setTSDF(float value) {
        value = std::max(-1.0f, std::min(1.0f, value));
        tsdf = static_cast<int16_t>(value * 32767.0f);
    }
};

class TSDFVolume {
public:
    struct Params {
        // Volume size in meters
        float sizeX = 2.0f;
        float sizeY = 2.0f;
        float sizeZ = 2.0f;

        // Volume resolution (number of voxels)
        int resolutionX = 256;
        int resolutionY = 256;
        int resolutionZ = 256;

        // TSDF parameters
        float truncationDist = 0.04f;  // 4cm truncation distance
        float maxWeight = 100.0f;

        // Volume origin (world coordinates of voxel [0,0,0])
        Vec3 origin = Vec3(-1.0f, -1.0f, 0.0f);

        // Computed properties
        float voxelSize() const { return sizeX / resolutionX; }
    };

    // Camera intrinsics (simplified)
    struct Intrinsics {
        float fx, fy;     // Focal length
        float cx, cy;     // Principal point
        int width, height;
    };

    TSDFVolume(const Params& params);
    ~TSDFVolume();

    // Integrate a depth frame into the volume
    void integrate(
        const uint16_t* depthData,    // Depth in millimeters
        const uint8_t* colorData,     // RGB data (can be nullptr)
        const Intrinsics& intrinsics,
        const Mat4& cameraPose        // Camera pose in world coordinates
    );

    // Reset the volume
    void reset();

    // Accessors
    const Params& params() const { return params_; }
    TSDFVoxel& voxelAt(int x, int y, int z);
    const TSDFVoxel& voxelAt(int x, int y, int z) const;

    // Coordinate conversions
    Vec3 voxelToWorld(int x, int y, int z) const;
    Vec3 voxelToWorld(const Vec3& voxelCoord) const;
    bool worldToVoxel(const Vec3& worldPos, int& x, int& y, int& z) const;

    // Get interpolated TSDF value at world position
    float getTSDFAt(const Vec3& worldPos) const;

    // Get raw voxel data for Marching Cubes
    const std::vector<TSDFVoxel>& voxels() const { return voxels_; }
    size_t voxelIndex(int x, int y, int z) const;

private:
    Params params_;
    std::vector<TSDFVoxel> voxels_;
};
