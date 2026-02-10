#include "ICPTracker.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

ICPTracker::ICPTracker(const Params& params)
    : params_(params)
{
}

bool ICPTracker::align(
    const uint16_t* depthData,
    const TSDFVolume::Intrinsics& intrinsics,
    const TSDFVolume& volume,
    const Mat4& initialPose,
    Mat4& refinedPose
) {
    Mat4 currentPose = initialPose;
    lastError_ = std::numeric_limits<float>::max();
    lastIterations_ = 0;

    for (int iter = 0; iter < params_.maxIterations; iter++) {
        // Perform ICP iteration using projective correspondence
        Mat4 deltaPose;
        float error;

        if (!icpIterationProjective(depthData, intrinsics, volume,
                                    currentPose, deltaPose, error)) {
            // Not enough correspondences
            if (iter == 0) {
                // First iteration failed - likely TSDF too sparse
                refinedPose = initialPose;
                return false;
            }
            break;
        }

        // Update pose
        currentPose = deltaPose * currentPose;
        lastIterations_ = iter + 1;

        // Check convergence
        float errorDelta = std::abs(lastError_ - error);
        lastError_ = error;

        if (errorDelta < params_.convergenceThreshold) {
            break;
        }
    }

    refinedPose = currentPose;
    return lastIterations_ > 0;
}

void ICPTracker::raycastTSDF(
    const TSDFVolume& volume,
    const TSDFVolume::Intrinsics& intrinsics,
    const Mat4& pose,
    std::vector<Vec3>& points,
    std::vector<Vec3>& normals
) {
    points.clear();
    normals.clear();

    const auto& params = volume.params();
    float voxelSize = params.voxelSize();
    float stepSize = voxelSize * 0.5f;
    float maxDist = 2.0f;  // Maximum ray distance

    // Compute inverse pose (world to camera)
    Mat4 poseInv;
    poseInv.m[0] = pose.m[0];  poseInv.m[4] = pose.m[1];  poseInv.m[8] = pose.m[2];
    poseInv.m[1] = pose.m[4];  poseInv.m[5] = pose.m[5];  poseInv.m[9] = pose.m[6];
    poseInv.m[2] = pose.m[8];  poseInv.m[6] = pose.m[9];  poseInv.m[10] = pose.m[10];
    Vec3 t(pose.m[12], pose.m[13], pose.m[14]);
    poseInv.m[12] = -(poseInv.m[0] * t.x + poseInv.m[4] * t.y + poseInv.m[8] * t.z);
    poseInv.m[13] = -(poseInv.m[1] * t.x + poseInv.m[5] * t.y + poseInv.m[9] * t.z);
    poseInv.m[14] = -(poseInv.m[2] * t.x + poseInv.m[6] * t.y + poseInv.m[10] * t.z);
    poseInv.m[3] = 0; poseInv.m[7] = 0; poseInv.m[11] = 0; poseInv.m[15] = 1;

    // Camera position in world coordinates
    Vec3 camPos(pose.m[12], pose.m[13], pose.m[14]);

    // Downsample for performance (every 4th pixel)
    int step = 4;

    for (int v = 0; v < intrinsics.height; v += step) {
        for (int u = 0; u < intrinsics.width; u += step) {
            // Compute ray direction in camera space
            float x = (u - intrinsics.cx) / intrinsics.fx;
            float y = (v - intrinsics.cy) / intrinsics.fy;
            float z = 1.0f;

            // Transform to world space
            Vec3 rayDirCam(x, y, z);
            Vec3 rayDir = pose.transformDirection(rayDirCam);
            float len = std::sqrt(rayDir.x * rayDir.x + rayDir.y * rayDir.y + rayDir.z * rayDir.z);
            rayDir.x /= len;
            rayDir.y /= len;
            rayDir.z /= len;

            // Ray marching
            float prevTSDF = 1.0f;
            bool foundSurface = false;
            Vec3 surfacePoint;

            for (float dist = 0.3f; dist < maxDist; dist += stepSize) {
                Vec3 pos;
                pos.x = camPos.x + rayDir.x * dist;
                pos.y = camPos.y + rayDir.y * dist;
                pos.z = camPos.z + rayDir.z * dist;

                float tsdf = volume.getTSDFAt(pos);

                // Check for zero crossing (surface)
                if (prevTSDF > 0 && tsdf <= 0) {
                    // Interpolate to find exact position
                    float t_interp = prevTSDF / (prevTSDF - tsdf);
                    surfacePoint.x = camPos.x + rayDir.x * (dist - stepSize + t_interp * stepSize);
                    surfacePoint.y = camPos.y + rayDir.y * (dist - stepSize + t_interp * stepSize);
                    surfacePoint.z = camPos.z + rayDir.z * (dist - stepSize + t_interp * stepSize);
                    foundSurface = true;
                    break;
                }

                prevTSDF = tsdf;
            }

            if (foundSurface) {
                // Compute normal from TSDF gradient
                float delta = voxelSize;
                Vec3 normal;
                normal.x = volume.getTSDFAt(Vec3(surfacePoint.x + delta, surfacePoint.y, surfacePoint.z)) -
                           volume.getTSDFAt(Vec3(surfacePoint.x - delta, surfacePoint.y, surfacePoint.z));
                normal.y = volume.getTSDFAt(Vec3(surfacePoint.x, surfacePoint.y + delta, surfacePoint.z)) -
                           volume.getTSDFAt(Vec3(surfacePoint.x, surfacePoint.y - delta, surfacePoint.z));
                normal.z = volume.getTSDFAt(Vec3(surfacePoint.x, surfacePoint.y, surfacePoint.z + delta)) -
                           volume.getTSDFAt(Vec3(surfacePoint.x, surfacePoint.y, surfacePoint.z - delta));

                float nlen = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
                if (nlen > 1e-6f) {
                    normal.x /= nlen;
                    normal.y /= nlen;
                    normal.z /= nlen;

                    points.push_back(surfacePoint);
                    normals.push_back(normal);
                }
            }
        }
    }
}

void ICPTracker::depthToPointCloud(
    const uint16_t* depthData,
    const TSDFVolume::Intrinsics& intrinsics,
    std::vector<Vec3>& points,
    std::vector<Vec3>& normals
) {
    points.clear();
    normals.clear();

    int step = 4;  // Downsample for performance

    for (int v = step; v < intrinsics.height - step; v += step) {
        for (int u = step; u < intrinsics.width - step; u += step) {
            int idx = v * intrinsics.width + u;
            uint16_t depthMM = depthData[idx];

            if (depthMM == 0 || depthMM > 1500) continue;  // Invalid or too far

            float depth = depthMM * 0.001f;

            // Back-project to 3D
            Vec3 point;
            point.x = (u - intrinsics.cx) / intrinsics.fx * depth;
            point.y = (v - intrinsics.cy) / intrinsics.fy * depth;
            point.z = depth;

            // Compute normal from depth gradients
            Vec3 normal = computeNormalFromDepth(depthData, u, v,
                intrinsics.width, intrinsics.height,
                intrinsics.fx, intrinsics.fy);

            if (normal.z != 0) {  // Valid normal
                points.push_back(point);
                normals.push_back(normal);
            }
        }
    }
}

Vec3 ICPTracker::computeNormalFromDepth(
    const uint16_t* depthData,
    int x, int y, int width, int height,
    float fx, float fy
) {
    Vec3 invalid(0, 0, 0);

    // Get neighboring depths
    int idx = y * width + x;
    int idxL = y * width + (x - 1);
    int idxR = y * width + (x + 1);
    int idxU = (y - 1) * width + x;
    int idxD = (y + 1) * width + x;

    uint16_t d = depthData[idx];
    uint16_t dL = depthData[idxL];
    uint16_t dR = depthData[idxR];
    uint16_t dU = depthData[idxU];
    uint16_t dD = depthData[idxD];

    if (d == 0 || dL == 0 || dR == 0 || dU == 0 || dD == 0) {
        return invalid;
    }

    // Convert to meters
    float depth = d * 0.001f;
    float depthL = dL * 0.001f;
    float depthR = dR * 0.001f;
    float depthU = dU * 0.001f;
    float depthD = dD * 0.001f;

    // Check for depth discontinuities
    float threshold = 0.05f;  // 5cm
    if (std::abs(depthL - depth) > threshold || std::abs(depthR - depth) > threshold ||
        std::abs(depthU - depth) > threshold || std::abs(depthD - depth) > threshold) {
        return invalid;
    }

    // Compute 3D points
    Vec3 pC, pL, pR, pU, pD;
    pC.x = (x - width / 2.0f) / fx * depth;
    pC.y = (y - height / 2.0f) / fy * depth;
    pC.z = depth;

    pL.x = (x - 1 - width / 2.0f) / fx * depthL;
    pL.y = (y - height / 2.0f) / fy * depthL;
    pL.z = depthL;

    pR.x = (x + 1 - width / 2.0f) / fx * depthR;
    pR.y = (y - height / 2.0f) / fy * depthR;
    pR.z = depthR;

    pU.x = (x - width / 2.0f) / fx * depthU;
    pU.y = (y - 1 - height / 2.0f) / fy * depthU;
    pU.z = depthU;

    pD.x = (x - width / 2.0f) / fx * depthD;
    pD.y = (y + 1 - height / 2.0f) / fy * depthD;
    pD.z = depthD;

    // Compute tangent vectors
    Vec3 dx(pR.x - pL.x, pR.y - pL.y, pR.z - pL.z);
    Vec3 dy(pD.x - pU.x, pD.y - pU.y, pD.z - pU.z);

    // Cross product for normal
    Vec3 normal;
    normal.x = dy.y * dx.z - dy.z * dx.y;
    normal.y = dy.z * dx.x - dy.x * dx.z;
    normal.z = dy.x * dx.y - dy.y * dx.x;

    float len = std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z);
    if (len < 1e-6f) {
        return invalid;
    }

    normal.x /= len;
    normal.y /= len;
    normal.z /= len;

    // Make normal point towards camera (negative z)
    if (normal.z > 0) {
        normal.x = -normal.x;
        normal.y = -normal.y;
        normal.z = -normal.z;
    }

    return normal;
}

bool ICPTracker::icpIteration(
    const std::vector<Vec3>& srcPoints,
    const std::vector<Vec3>& srcNormals,
    const std::vector<Vec3>& dstPoints,
    const std::vector<Vec3>& dstNormals,
    const Mat4& currentPose,
    Mat4& deltaPose,
    float& error
) {
    // This method is no longer used - see icpIterationProjective
    deltaPose = Mat4::identity();
    error = 0;
    return false;
}

bool ICPTracker::icpIterationProjective(
    const uint16_t* depthData,
    const TSDFVolume::Intrinsics& intrinsics,
    const TSDFVolume& volume,
    const Mat4& currentPose,
    Mat4& deltaPose,
    float& error
) {
    // Build linear system for point-to-plane ICP using projective correspondence
    // For each pixel in depth image:
    //   1. Back-project to 3D (source point)
    //   2. Transform to world using current pose
    //   3. Raycast TSDF at that location to get model point and normal
    //   4. Compute point-to-plane error

    float A[36] = {0};  // 6x6 matrix
    float b[6] = {0};   // 6x1 vector
    int correspondences = 0;
    error = 0;

    const auto& params = volume.params();
    float voxelSize = params.voxelSize();
    int step = 2;  // Process every 2nd pixel

    // Camera position from pose
    Vec3 camPos(currentPose.m[12], currentPose.m[13], currentPose.m[14]);

    for (int v = step; v < intrinsics.height - step; v += step) {
        for (int u = step; u < intrinsics.width - step; u += step) {
            int idx = v * intrinsics.width + u;
            uint16_t depthMM = depthData[idx];

            // Skip invalid depth
            if (depthMM == 0 || depthMM > 1500) continue;

            float depth = depthMM * 0.001f;

            // Back-project to camera space
            Vec3 srcCam;
            srcCam.x = (u - intrinsics.cx) / intrinsics.fx * depth;
            srcCam.y = (v - intrinsics.cy) / intrinsics.fy * depth;
            srcCam.z = depth;

            // Transform to world space
            Vec3 srcWorld = currentPose.transformPoint(srcCam);

            // Get TSDF value and check if near surface
            float tsdf = volume.getTSDFAt(srcWorld);
            if (std::abs(tsdf) > 0.8f) continue;  // Not near observed region

            // Compute normal from TSDF gradient (model normal)
            float delta = voxelSize;
            Vec3 dstN;
            dstN.x = volume.getTSDFAt(Vec3(srcWorld.x + delta, srcWorld.y, srcWorld.z)) -
                     volume.getTSDFAt(Vec3(srcWorld.x - delta, srcWorld.y, srcWorld.z));
            dstN.y = volume.getTSDFAt(Vec3(srcWorld.x, srcWorld.y + delta, srcWorld.z)) -
                     volume.getTSDFAt(Vec3(srcWorld.x, srcWorld.y - delta, srcWorld.z));
            dstN.z = volume.getTSDFAt(Vec3(srcWorld.x, srcWorld.y, srcWorld.z + delta)) -
                     volume.getTSDFAt(Vec3(srcWorld.x, srcWorld.y, srcWorld.z - delta));

            float nlen = std::sqrt(dstN.x * dstN.x + dstN.y * dstN.y + dstN.z * dstN.z);
            if (nlen < 1e-6f) continue;
            dstN.x /= nlen;
            dstN.y /= nlen;
            dstN.z /= nlen;

            // The model point is approximately srcWorld moved along the gradient by tsdf distance
            Vec3 dst;
            dst.x = srcWorld.x - tsdf * params.truncationDist * dstN.x;
            dst.y = srcWorld.y - tsdf * params.truncationDist * dstN.y;
            dst.z = srcWorld.z - tsdf * params.truncationDist * dstN.z;

            // Compute difference
            Vec3 diff(srcWorld.x - dst.x, srcWorld.y - dst.y, srcWorld.z - dst.z);
            float dist = std::sqrt(diff.x * diff.x + diff.y * diff.y + diff.z * diff.z);

            // Distance threshold
            if (dist > params_.distanceThreshold) continue;

            // Point-to-plane error: residual = n . (src - dst)
            float residual = dstN.x * diff.x + dstN.y * diff.y + dstN.z * diff.z;

            // Jacobian: [n x src, n]
            Vec3 cross;
            cross.x = srcWorld.y * dstN.z - srcWorld.z * dstN.y;
            cross.y = srcWorld.z * dstN.x - srcWorld.x * dstN.z;
            cross.z = srcWorld.x * dstN.y - srcWorld.y * dstN.x;

            float J[6] = {cross.x, cross.y, cross.z, dstN.x, dstN.y, dstN.z};

            // Accumulate A^T * A and A^T * b
            for (int r = 0; r < 6; r++) {
                for (int c = 0; c < 6; c++) {
                    A[r * 6 + c] += J[r] * J[c];
                }
                b[r] += J[r] * residual;
            }

            error += residual * residual;
            correspondences++;
        }
    }

    if (correspondences < 30) {  // Very low threshold for robustness
        deltaPose = Mat4::identity();
        return false;
    }

    error = std::sqrt(error / correspondences);

    // Solve linear system
    float x[6];
    if (!solveLinearSystem(A, b, x)) {
        deltaPose = Mat4::identity();
        return false;
    }

    // Convert solution to transformation matrix
    // x = [rx, ry, rz, tx, ty, tz]
    float rx = -x[0], ry = -x[1], rz = -x[2];
    float tx = -x[3], ty = -x[4], tz = -x[5];

    // Small angle approximation for rotation
    deltaPose = Mat4::identity();
    deltaPose.m[0] = 1;      deltaPose.m[4] = -rz;    deltaPose.m[8] = ry;     deltaPose.m[12] = tx;
    deltaPose.m[1] = rz;     deltaPose.m[5] = 1;      deltaPose.m[9] = -rx;    deltaPose.m[13] = ty;
    deltaPose.m[2] = -ry;    deltaPose.m[6] = rx;     deltaPose.m[10] = 1;     deltaPose.m[14] = tz;
    deltaPose.m[3] = 0;      deltaPose.m[7] = 0;      deltaPose.m[11] = 0;     deltaPose.m[15] = 1;

    return true;
}

bool ICPTracker::solveLinearSystem(const float* A, const float* b, float* x) {
    // Solve 6x6 system using Gaussian elimination with partial pivoting
    float augmented[6][7];

    // Copy to augmented matrix
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            augmented[i][j] = A[i * 6 + j];
        }
        augmented[i][6] = b[i];
    }

    // Forward elimination
    for (int col = 0; col < 6; col++) {
        // Find pivot
        int maxRow = col;
        float maxVal = std::abs(augmented[col][col]);
        for (int row = col + 1; row < 6; row++) {
            if (std::abs(augmented[row][col]) > maxVal) {
                maxVal = std::abs(augmented[row][col]);
                maxRow = row;
            }
        }

        if (maxVal < 1e-10f) {
            return false;  // Singular matrix
        }

        // Swap rows
        if (maxRow != col) {
            for (int j = 0; j < 7; j++) {
                std::swap(augmented[col][j], augmented[maxRow][j]);
            }
        }

        // Eliminate
        for (int row = col + 1; row < 6; row++) {
            float factor = augmented[row][col] / augmented[col][col];
            for (int j = col; j < 7; j++) {
                augmented[row][j] -= factor * augmented[col][j];
            }
        }
    }

    // Back substitution
    for (int i = 5; i >= 0; i--) {
        x[i] = augmented[i][6];
        for (int j = i + 1; j < 6; j++) {
            x[i] -= augmented[i][j] * x[j];
        }
        x[i] /= augmented[i][i];
    }

    return true;
}
