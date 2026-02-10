#pragma once

#include "Math.hpp"
#include "TSDFVolume.hpp"
#include <vector>

class ICPTracker {
public:
    struct Params {
        int maxIterations = 10;
        float distanceThreshold = 0.05f;   // 5cm max correspondence distance
        float angleThreshold = 0.9f;       // cos(25 degrees)
        float convergenceThreshold = 1e-6f;
        int pyrLevels = 3;                 // Number of pyramid levels
    };

    ICPTracker(const Params& params = Params());
    ~ICPTracker() = default;

    // Align current frame to TSDF model
    // Returns the refined camera pose
    bool align(
        const uint16_t* depthData,
        const TSDFVolume::Intrinsics& intrinsics,
        const TSDFVolume& volume,
        const Mat4& initialPose,
        Mat4& refinedPose
    );

    // Get last alignment error
    float getLastError() const { return lastError_; }
    int getLastIterations() const { return lastIterations_; }

private:
    Params params_;
    float lastError_ = 0.0f;
    int lastIterations_ = 0;

    // Intermediate data structures
    std::vector<Vec3> srcPoints_;      // Current frame points
    std::vector<Vec3> srcNormals_;     // Current frame normals
    std::vector<Vec3> dstPoints_;      // Model points (from raycast)
    std::vector<Vec3> dstNormals_;     // Model normals

    // Raycast TSDF to get model points and normals
    void raycastTSDF(
        const TSDFVolume& volume,
        const TSDFVolume::Intrinsics& intrinsics,
        const Mat4& pose,
        std::vector<Vec3>& points,
        std::vector<Vec3>& normals
    );

    // Convert depth image to point cloud with normals
    void depthToPointCloud(
        const uint16_t* depthData,
        const TSDFVolume::Intrinsics& intrinsics,
        std::vector<Vec3>& points,
        std::vector<Vec3>& normals
    );

    // Compute normal from depth gradients
    Vec3 computeNormalFromDepth(
        const uint16_t* depthData,
        int x, int y, int width, int height,
        float fx, float fy
    );

    // Single ICP iteration using point-to-plane (legacy)
    bool icpIteration(
        const std::vector<Vec3>& srcPoints,
        const std::vector<Vec3>& srcNormals,
        const std::vector<Vec3>& dstPoints,
        const std::vector<Vec3>& dstNormals,
        const Mat4& currentPose,
        Mat4& deltaPose,
        float& error
    );

    // Single ICP iteration using projective correspondence (more robust)
    bool icpIterationProjective(
        const uint16_t* depthData,
        const TSDFVolume::Intrinsics& intrinsics,
        const TSDFVolume& volume,
        const Mat4& currentPose,
        Mat4& deltaPose,
        float& error
    );

    // Solve 6x6 linear system for rigid transformation
    bool solveLinearSystem(
        const float* A,  // 6x6 matrix (row-major)
        const float* b,  // 6x1 vector
        float* x         // 6x1 solution
    );
};
