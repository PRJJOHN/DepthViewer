#include "StereoTracker.hpp"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <set>

StereoTracker::StereoTracker(const Params& params)
    : params_(params)
{
    // Create ORB detector optimized for IR images
    orb_ = cv::ORB::create(
        params_.maxFeatures,
        1.2f,   // scaleFactor
        8,      // nlevels
        31,     // edgeThreshold
        0,      // firstLevel
        2,      // WTA_K
        cv::ORB::HARRIS_SCORE,
        31,     // patchSize
        25      // fastThreshold (higher for IR noise)
    );

    matcher_ = cv::BFMatcher::create(cv::NORM_HAMMING, true);
}

void StereoTracker::reset() {
    initialized_ = false;
    prevLeftImage_.release();
    prevKeypoints_.clear();
    prevDescriptors_.release();
    prevPoints3D_.clear();
    lastMatchCount_ = 0;
    lastInlierCount_ = 0;
    lastStereoPoints_ = 0;
    frameCount_ = 0;
}

void StereoTracker::detectAndCompute(
    const cv::Mat& image,
    std::vector<cv::KeyPoint>& keypoints,
    cv::Mat& descriptors
) {
    orb_->detectAndCompute(image, cv::noArray(), keypoints, descriptors);
}

std::vector<cv::DMatch> StereoTracker::matchFeatures(
    const cv::Mat& desc1,
    const cv::Mat& desc2
) {
    if (desc1.empty() || desc2.empty()) return {};

    std::vector<cv::DMatch> matches;
    matcher_->match(desc1, desc2, matches);

    if (matches.empty()) return {};

    // Filter by distance
    float minDist = matches[0].distance;
    for (const auto& m : matches) {
        if (m.distance < minDist) minDist = m.distance;
    }

    float distThresh = std::max(2.0f * minDist, 30.0f);
    std::vector<cv::DMatch> goodMatches;
    for (const auto& m : matches) {
        if (m.distance < distThresh) {
            goodMatches.push_back(m);
        }
    }

    return goodMatches;
}

std::vector<cv::Point3f> StereoTracker::triangulatePoints(
    const std::vector<cv::KeyPoint>& leftKeypoints,
    const cv::Mat& leftDescriptors,
    const cv::Mat& irRight,
    const StereoIntrinsics& intrinsics
) {
    std::vector<cv::Point3f> points3D(leftKeypoints.size(), cv::Point3f(0, 0, 0));

    if (leftKeypoints.empty()) return points3D;

    // Detect features in right image
    std::vector<cv::KeyPoint> rightKeypoints;
    cv::Mat rightDescriptors;
    detectAndCompute(irRight, rightKeypoints, rightDescriptors);

    if (rightKeypoints.empty()) return points3D;

    // Match left to right
    std::vector<cv::DMatch> stereoMatches = matchFeatures(leftDescriptors, rightDescriptors);

    lastStereoPoints_ = 0;

    for (const auto& m : stereoMatches) {
        const cv::Point2f& ptL = leftKeypoints[m.queryIdx].pt;
        const cv::Point2f& ptR = rightKeypoints[m.trainIdx].pt;

        // Epipolar constraint: y coordinates should be similar (rectified stereo)
        if (std::abs(ptL.y - ptR.y) > 2.0f) continue;

        // Disparity = xL - xR (should be positive for objects in front)
        float disparity = ptL.x - ptR.x;

        // Valid disparity range
        if (disparity < 1.0f || disparity > 128.0f) continue;

        // Triangulate: Z = baseline * fx / disparity
        float Z = intrinsics.baseline * intrinsics.fx / disparity;

        if (Z < params_.minDepth || Z > params_.maxDepth) continue;

        // Compute X and Y
        float X = (ptL.x - intrinsics.cx) * Z / intrinsics.fx;
        float Y = (ptL.y - intrinsics.cy) * Z / intrinsics.fy;

        points3D[m.queryIdx] = cv::Point3f(X, Y, Z);
        lastStereoPoints_++;
    }

    return points3D;
}

float StereoTracker::getTranslationMagnitude(const Mat4& pose) {
    float tx = pose.m[12];
    float ty = pose.m[13];
    float tz = pose.m[14];
    return std::sqrt(tx * tx + ty * ty + tz * tz);
}

float StereoTracker::getRotationMagnitude(const Mat4& pose) {
    float trace = pose.m[0] + pose.m[5] + pose.m[10];
    float cosTheta = (trace - 1.0f) / 2.0f;
    cosTheta = std::max(-1.0f, std::min(1.0f, cosTheta));
    return std::acos(cosTheta);
}

bool StereoTracker::track(
    const cv::Mat& irLeft,
    const cv::Mat& irRight,
    const cv::Mat& depthImage,
    const StereoIntrinsics& intrinsics,
    const Mat4& previousPose,
    Mat4& currentPose
) {
    // Detect features in left image
    std::vector<cv::KeyPoint> currKeypoints;
    cv::Mat currDescriptors;
    detectAndCompute(irLeft, currKeypoints, currDescriptors);

    if (currKeypoints.empty()) {
        std::cout << "Stereo: No features detected" << std::endl;
        currentPose = previousPose;
        return false;
    }

    // Triangulate 3D points using stereo
    std::vector<cv::Point3f> currPoints3D = triangulatePoints(
        currKeypoints, currDescriptors, irRight, intrinsics
    );

    // First frame: initialize
    if (!initialized_) {
        prevLeftImage_ = irLeft.clone();
        prevKeypoints_ = currKeypoints;
        prevDescriptors_ = currDescriptors.clone();
        prevPoints3D_ = currPoints3D;

        initialized_ = true;
        frameCount_ = 1;
        currentPose = previousPose;

        std::cout << "Stereo: Initialized with " << currKeypoints.size()
                  << " features, " << lastStereoPoints_ << " stereo points" << std::endl;
        return true;
    }

    // Match against previous frame
    std::vector<cv::DMatch> matches = matchFeatures(prevDescriptors_, currDescriptors);
    lastMatchCount_ = static_cast<int>(matches.size());

    bool trackingSuccess = false;
    std::vector<int> matchInliers;

    if (lastMatchCount_ >= params_.minMatches) {
        // Extract 3D-2D correspondences
        // Use previous frame's 3D points and current frame's 2D points
        std::vector<cv::Point3f> pts3D;
        std::vector<cv::Point2f> pts2D;
        std::vector<int> validIndices;

        for (size_t i = 0; i < matches.size(); i++) {
            const auto& m = matches[i];
            const cv::Point3f& pt3d = prevPoints3D_[m.queryIdx];

            if (pt3d.z > params_.minDepth && pt3d.z < params_.maxDepth) {
                pts3D.push_back(pt3d);
                pts2D.push_back(currKeypoints[m.trainIdx].pt);
                validIndices.push_back(static_cast<int>(i));
            }
        }

        if (pts3D.size() >= 10) {
            cv::Mat cameraMatrix = (cv::Mat_<double>(3, 3) <<
                intrinsics.fx, 0, intrinsics.cx,
                0, intrinsics.fy, intrinsics.cy,
                0, 0, 1
            );
            cv::Mat distCoeffs = cv::Mat::zeros(4, 1, CV_64F);

            cv::Mat rvec, tvec;
            std::vector<int> pnpInliers;

            bool success = cv::solvePnPRansac(
                pts3D, pts2D, cameraMatrix, distCoeffs,
                rvec, tvec,
                false,
                500,  // iterations
                params_.ransacReprojThresh,
                0.99,
                pnpInliers,
                cv::SOLVEPNP_ITERATIVE
            );

            if (success && pnpInliers.size() >= 10) {
                lastInlierCount_ = static_cast<int>(pnpInliers.size());

                for (int idx : pnpInliers) {
                    if (idx < static_cast<int>(validIndices.size())) {
                        matchInliers.push_back(validIndices[idx]);
                    }
                }

                // Convert to relative motion
                cv::Mat R;
                cv::Rodrigues(rvec, R);
                cv::Mat R_inv = R.t();
                cv::Mat t_inv = -R_inv * tvec;

                Mat4 relativeMotion = Mat4::identity();
                for (int i = 0; i < 3; i++) {
                    for (int j = 0; j < 3; j++) {
                        relativeMotion.m[j * 4 + i] = static_cast<float>(R_inv.at<double>(i, j));
                    }
                }
                relativeMotion.m[12] = static_cast<float>(t_inv.at<double>(0));
                relativeMotion.m[13] = static_cast<float>(t_inv.at<double>(1));
                relativeMotion.m[14] = static_cast<float>(t_inv.at<double>(2));

                // Validate motion
                float translation = getTranslationMagnitude(relativeMotion);
                float rotation = getRotationMagnitude(relativeMotion);

                if (translation < params_.maxTranslationPerFrame &&
                    rotation < params_.maxRotationPerFrame) {
                    currentPose = previousPose * relativeMotion;
                    trackingSuccess = true;

                    if (frameCount_ % 30 == 0) {
                        float inlierRatio = static_cast<float>(pnpInliers.size()) / pts3D.size();
                        std::cout << "Stereo: " << pnpInliers.size() << "/" << pts3D.size()
                                  << " inliers (" << (inlierRatio * 100) << "%), "
                                  << "stereo=" << lastStereoPoints_
                                  << ", t=" << translation * 100 << "cm" << std::endl;
                    }
                } else {
                    std::cout << "Stereo: Motion too large: t=" << translation * 100
                              << "cm, r=" << rotation * 57.3 << "deg" << std::endl;
                }
            }
        }
    }

    // Create debug visualization
    if (!prevLeftImage_.empty()) {
        cv::Mat combined;
        cv::hconcat(prevLeftImage_, irLeft, combined);
        cv::cvtColor(combined, debugImage_, cv::COLOR_GRAY2BGR);

        std::set<int> inlierSet(matchInliers.begin(), matchInliers.end());

        for (size_t i = 0; i < matches.size(); i++) {
            const auto& m = matches[i];
            cv::Point2f pt1 = prevKeypoints_[m.queryIdx].pt;
            cv::Point2f pt2 = currKeypoints[m.trainIdx].pt;
            pt2.x += prevLeftImage_.cols;

            cv::Scalar color = inlierSet.count(static_cast<int>(i)) > 0 ?
                cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);

            cv::line(debugImage_, pt1, pt2, color, 1);
            cv::circle(debugImage_, pt1, 3, color, -1);
            cv::circle(debugImage_, pt2, 3, color, -1);
        }

        char text[128];
        snprintf(text, sizeof(text), "Stereo: Matches=%d, Inliers=%d, 3D=%d",
                 lastMatchCount_, lastInlierCount_, lastStereoPoints_);
        cv::putText(debugImage_, text, cv::Point(10, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
    }

    // Always update previous frame for frame-to-frame tracking
    prevLeftImage_ = irLeft.clone();
    prevKeypoints_ = currKeypoints;
    prevDescriptors_ = currDescriptors.clone();
    prevPoints3D_ = currPoints3D;

    if (!trackingSuccess) {
        currentPose = previousPose;
        lastInlierCount_ = 0;
        std::cout << "Stereo: Tracking lost (matches=" << lastMatchCount_
                  << ", stereo=" << lastStereoPoints_ << ")" << std::endl;
    }

    frameCount_++;
    return trackingSuccess;
}
