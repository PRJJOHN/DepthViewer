#include "TSDFVolume.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

TSDFVolume::TSDFVolume(const Params& params)
    : params_(params)
{
    size_t totalVoxels = static_cast<size_t>(params_.resolutionX) *
                         params_.resolutionY * params_.resolutionZ;
    voxels_.resize(totalVoxels);

    std::cout << "TSDF Volume created:" << std::endl;
    std::cout << "  Size: " << params_.sizeX << " x " << params_.sizeY << " x " << params_.sizeZ << " m" << std::endl;
    std::cout << "  Resolution: " << params_.resolutionX << " x " << params_.resolutionY << " x " << params_.resolutionZ << std::endl;
    std::cout << "  Voxel size: " << params_.voxelSize() * 1000.0f << " mm" << std::endl;
    std::cout << "  Memory: " << (totalVoxels * sizeof(TSDFVoxel)) / (1024 * 1024) << " MB" << std::endl;
}

TSDFVolume::~TSDFVolume() = default;

void TSDFVolume::reset() {
    for (auto& voxel : voxels_) {
        voxel = TSDFVoxel();
    }
}

size_t TSDFVolume::voxelIndex(int x, int y, int z) const {
    return static_cast<size_t>(z) * params_.resolutionY * params_.resolutionX +
           static_cast<size_t>(y) * params_.resolutionX +
           static_cast<size_t>(x);
}

TSDFVoxel& TSDFVolume::voxelAt(int x, int y, int z) {
    return voxels_[voxelIndex(x, y, z)];
}

const TSDFVoxel& TSDFVolume::voxelAt(int x, int y, int z) const {
    return voxels_[voxelIndex(x, y, z)];
}

Vec3 TSDFVolume::voxelToWorld(int x, int y, int z) const {
    float voxelSize = params_.voxelSize();
    return Vec3(
        params_.origin.x + (x + 0.5f) * voxelSize,
        params_.origin.y + (y + 0.5f) * voxelSize,
        params_.origin.z + (z + 0.5f) * voxelSize
    );
}

Vec3 TSDFVolume::voxelToWorld(const Vec3& voxelCoord) const {
    float voxelSize = params_.voxelSize();
    return Vec3(
        params_.origin.x + (voxelCoord.x + 0.5f) * voxelSize,
        params_.origin.y + (voxelCoord.y + 0.5f) * voxelSize,
        params_.origin.z + (voxelCoord.z + 0.5f) * voxelSize
    );
}

bool TSDFVolume::worldToVoxel(const Vec3& worldPos, int& x, int& y, int& z) const {
    float voxelSize = params_.voxelSize();

    float fx = (worldPos.x - params_.origin.x) / voxelSize;
    float fy = (worldPos.y - params_.origin.y) / voxelSize;
    float fz = (worldPos.z - params_.origin.z) / voxelSize;

    x = static_cast<int>(std::floor(fx));
    y = static_cast<int>(std::floor(fy));
    z = static_cast<int>(std::floor(fz));

    return x >= 0 && x < params_.resolutionX &&
           y >= 0 && y < params_.resolutionY &&
           z >= 0 && z < params_.resolutionZ;
}

float TSDFVolume::getTSDFAt(const Vec3& worldPos) const {
    float voxelSize = params_.voxelSize();

    // Get floating point voxel coordinates
    float fx = (worldPos.x - params_.origin.x) / voxelSize - 0.5f;
    float fy = (worldPos.y - params_.origin.y) / voxelSize - 0.5f;
    float fz = (worldPos.z - params_.origin.z) / voxelSize - 0.5f;

    int x0 = static_cast<int>(std::floor(fx));
    int y0 = static_cast<int>(std::floor(fy));
    int z0 = static_cast<int>(std::floor(fz));

    // Bounds check
    if (x0 < 0 || x0 >= params_.resolutionX - 1 ||
        y0 < 0 || y0 >= params_.resolutionY - 1 ||
        z0 < 0 || z0 >= params_.resolutionZ - 1) {
        return 1.0f;  // Outside volume
    }

    // Trilinear interpolation
    float dx = fx - x0;
    float dy = fy - y0;
    float dz = fz - z0;

    float c000 = voxelAt(x0, y0, z0).getTSDF();
    float c001 = voxelAt(x0, y0, z0 + 1).getTSDF();
    float c010 = voxelAt(x0, y0 + 1, z0).getTSDF();
    float c011 = voxelAt(x0, y0 + 1, z0 + 1).getTSDF();
    float c100 = voxelAt(x0 + 1, y0, z0).getTSDF();
    float c101 = voxelAt(x0 + 1, y0, z0 + 1).getTSDF();
    float c110 = voxelAt(x0 + 1, y0 + 1, z0).getTSDF();
    float c111 = voxelAt(x0 + 1, y0 + 1, z0 + 1).getTSDF();

    float c00 = c000 * (1 - dx) + c100 * dx;
    float c01 = c001 * (1 - dx) + c101 * dx;
    float c10 = c010 * (1 - dx) + c110 * dx;
    float c11 = c011 * (1 - dx) + c111 * dx;

    float c0 = c00 * (1 - dy) + c10 * dy;
    float c1 = c01 * (1 - dy) + c11 * dy;

    return c0 * (1 - dz) + c1 * dz;
}

void TSDFVolume::integrate(
    const uint16_t* depthData,
    const uint8_t* colorData,
    const Intrinsics& intrinsics,
    const Mat4& cameraPose
) {
    // Compute inverse camera pose (world to camera transform)
    // For simplicity, assume cameraPose is orthonormal, so inverse = transpose for rotation
    Mat4 poseInv;
    // Transpose rotation part
    poseInv.m[0] = cameraPose.m[0];  poseInv.m[4] = cameraPose.m[1];  poseInv.m[8] = cameraPose.m[2];
    poseInv.m[1] = cameraPose.m[4];  poseInv.m[5] = cameraPose.m[5];  poseInv.m[9] = cameraPose.m[6];
    poseInv.m[2] = cameraPose.m[8];  poseInv.m[6] = cameraPose.m[9];  poseInv.m[10] = cameraPose.m[10];
    // Translation: -R^T * t
    Vec3 t(cameraPose.m[12], cameraPose.m[13], cameraPose.m[14]);
    poseInv.m[12] = -(poseInv.m[0] * t.x + poseInv.m[4] * t.y + poseInv.m[8] * t.z);
    poseInv.m[13] = -(poseInv.m[1] * t.x + poseInv.m[5] * t.y + poseInv.m[9] * t.z);
    poseInv.m[14] = -(poseInv.m[2] * t.x + poseInv.m[6] * t.y + poseInv.m[10] * t.z);
    poseInv.m[3] = 0; poseInv.m[7] = 0; poseInv.m[11] = 0; poseInv.m[15] = 1;

    float truncDist = params_.truncationDist;
    float maxWeight = params_.maxWeight;

    // Iterate over all voxels
    #pragma omp parallel for collapse(3) schedule(dynamic)
    for (int vz = 0; vz < params_.resolutionZ; vz++) {
        for (int vy = 0; vy < params_.resolutionY; vy++) {
            for (int vx = 0; vx < params_.resolutionX; vx++) {
                // Get voxel center in world coordinates
                Vec3 worldPos = voxelToWorld(vx, vy, vz);

                // Transform to camera coordinates
                Vec3 camPos = poseInv.transformPoint(worldPos);

                // Skip if behind camera
                if (camPos.z <= 0) continue;

                // Project to image plane
                float u = camPos.x / camPos.z * intrinsics.fx + intrinsics.cx;
                float v = camPos.y / camPos.z * intrinsics.fy + intrinsics.cy;

                // Check bounds
                int px = static_cast<int>(u + 0.5f);
                int py = static_cast<int>(v + 0.5f);

                if (px < 0 || px >= intrinsics.width ||
                    py < 0 || py >= intrinsics.height) continue;

                // Get depth value
                int depthIdx = py * intrinsics.width + px;
                uint16_t depthMM = depthData[depthIdx];

                if (depthMM == 0) continue;  // Invalid depth

                float depth = depthMM * 0.001f;  // Convert to meters

                // Compute signed distance
                float sdf = depth - camPos.z;

                // Skip if too far from surface
                if (sdf < -truncDist) continue;

                // Truncate
                float tsdfValue = std::min(1.0f, sdf / truncDist);

                // Get current voxel
                TSDFVoxel& voxel = voxelAt(vx, vy, vz);
                float oldTSDF = voxel.getTSDF();
                float oldWeight = voxel.weight;
                float newWeight = 1.0f;

                // Weighted average fusion
                float combinedWeight = oldWeight + newWeight;
                float newTSDF = (oldTSDF * oldWeight + tsdfValue * newWeight) / combinedWeight;

                voxel.setTSDF(newTSDF);
                voxel.weight = static_cast<uint16_t>(std::min(combinedWeight, maxWeight));

                // Fuse color (only near surface)
                if (colorData && sdf > -truncDist && sdf < truncDist * 0.5f) {
                    int colorIdx = depthIdx * 3;
                    uint8_t newR = colorData[colorIdx + 2];  // BGR to RGB
                    uint8_t newG = colorData[colorIdx + 1];
                    uint8_t newB = colorData[colorIdx + 0];

                    float colorOldWeight = voxel.colorWeight;
                    float colorCombinedWeight = colorOldWeight + 1.0f;

                    voxel.r = static_cast<uint8_t>((voxel.r * colorOldWeight + newR) / colorCombinedWeight);
                    voxel.g = static_cast<uint8_t>((voxel.g * colorOldWeight + newG) / colorCombinedWeight);
                    voxel.b = static_cast<uint8_t>((voxel.b * colorOldWeight + newB) / colorCombinedWeight);
                    voxel.colorWeight = static_cast<uint8_t>(std::min(colorCombinedWeight, 255.0f));
                }
            }
        }
    }
}
