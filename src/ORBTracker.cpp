#include "ORBTracker.hpp"
#include <iostream>
#include <set>
#include <cmath>
#include <algorithm>

ORBTracker::ORBTracker(const Params& params)
    : params_(params)
{
    // Create ORB detector with more features
    orb_ = cv::ORB::create(
        params_.maxFeatures,
        1.2f,   // scaleFactor
        8,      // nlevels
        31,     // edgeThreshold
        0,      // firstLevel
        2,      // WTA_K
        cv::ORB::HARRIS_SCORE,
        31,     // patchSize
        20      // fastThreshold
    );

    // Create brute-force matcher with Hamming distance for ORB
    matcher_ = cv::BFMatcher::create(cv::NORM_HAMMING, true);  // crossCheck = true
}

void ORBTracker::reset() {
    initialized_ = false;
    prevColorImage_.release();
    prevDepthImage_.release();
    prevKeypoints_.clear();
    prevDescriptors_.release();
    prevPoints3D_.clear();
    prevDepths_.clear();
    lastMatchCount_ = 0;
    lastInlierCount_ = 0;
    keyframeCount_ = 0;
    keyframePose_ = Mat4::identity();
    accumulatedMotion_ = Mat4::identity();
}

float ORBTracker::getTranslationMagnitude(const Mat4& pose) {
    float tx = pose.m[12];
    float ty = pose.m[13];
    float tz = pose.m[14];
    return std::sqrt(tx * tx + ty * ty + tz * tz);
}

float ORBTracker::getRotationMagnitude(const Mat4& pose) {
    // Extract rotation angle from rotation matrix using trace
    // trace(R) = 1 + 2*cos(theta)
    float trace = pose.m[0] + pose.m[5] + pose.m[10];
    float cosTheta = (trace - 1.0f) / 2.0f;
    cosTheta = std::max(-1.0f, std::min(1.0f, cosTheta));
    return std::acos(cosTheta);
}

bool ORBTracker::isMotionValid(const Mat4& relativeMotion) {
    float translation = getTranslationMagnitude(relativeMotion);
    float rotation = getRotationMagnitude(relativeMotion);

    if (translation > params_.maxTranslationPerFrame) {
        std::cout << "ORB: Motion rejected - translation too large: " << translation * 100 << " cm" << std::endl;
        return false;
    }

    if (rotation > params_.maxRotationPerFrame) {
        std::cout << "ORB: Motion rejected - rotation too large: " << rotation * 180 / 3.14159 << " deg" << std::endl;
        return false;
    }

    return true;
}

bool ORBTracker::shouldUpdateKeyframe(const Mat4& relativeMotion) {
    float translation = getTranslationMagnitude(relativeMotion);
    float rotation = getRotationMagnitude(relativeMotion);

    return (translation > params_.keyframeTranslationThresh ||
            rotation > params_.keyframeRotationThresh);
}

void ORBTracker::detectAndCompute(
    const cv::Mat& colorImage,
    std::vector<cv::KeyPoint>& keypoints,
    cv::Mat& descriptors
) {
    cv::Mat grayImage;
    if (colorImage.channels() == 3) {
        cv::cvtColor(colorImage, grayImage, cv::COLOR_BGR2GRAY);
    } else {
        grayImage = colorImage;
    }

    orb_->detectAndCompute(grayImage, cv::noArray(), keypoints, descriptors);
}

std::vector<cv::Point3f> ORBTracker::backproject(
    const std::vector<cv::KeyPoint>& keypoints,
    const cv::Mat& depthImage,
    const TSDFVolume::Intrinsics& intrinsics
) {
    std::vector<cv::Point3f> points3D;
    points3D.reserve(keypoints.size());

    for (const auto& kp : keypoints) {
        int u = static_cast<int>(kp.pt.x + 0.5f);
        int v = static_cast<int>(kp.pt.y + 0.5f);

        if (u < 0 || u >= depthImage.cols || v < 0 || v >= depthImage.rows) {
            points3D.push_back(cv::Point3f(0, 0, 0));  // Invalid
            continue;
        }

        uint16_t depthMM = depthImage.at<uint16_t>(v, u);
        float depth = depthMM * 0.001f;  // Convert to meters

        if (depth < params_.minDepth || depth > params_.maxDepth) {
            points3D.push_back(cv::Point3f(0, 0, 0));  // Invalid
            continue;
        }

        // Backproject to 3D
        float x = (kp.pt.x - intrinsics.cx) / intrinsics.fx * depth;
        float y = (kp.pt.y - intrinsics.cy) / intrinsics.fy * depth;
        float z = depth;

        points3D.push_back(cv::Point3f(x, y, z));
    }

    return points3D;
}

std::vector<cv::DMatch> ORBTracker::matchFeatures(
    const cv::Mat& desc1,
    const cv::Mat& desc2
) {
    if (desc1.empty() || desc2.empty()) {
        return {};
    }

    // Use simple match with cross-check (already enabled in constructor)
    std::vector<cv::DMatch> matches;
    matcher_->match(desc1, desc2, matches);

    // Filter by distance threshold
    if (matches.empty()) return {};

    // Find minimum distance
    float minDist = matches[0].distance;
    for (const auto& m : matches) {
        if (m.distance < minDist) minDist = m.distance;
    }

    // Keep matches within reasonable distance
    float distThresh = std::max(2.0f * minDist, 30.0f);
    std::vector<cv::DMatch> goodMatches;
    for (const auto& m : matches) {
        if (m.distance < distThresh) {
            goodMatches.push_back(m);
        }
    }

    return goodMatches;
}

bool ORBTracker::estimatePose(
    const std::vector<cv::Point3f>& points3D,
    const std::vector<cv::Point2f>& points2D,
    const TSDFVolume::Intrinsics& intrinsics,
    cv::Mat& rvec,
    cv::Mat& tvec,
    std::vector<int>& inliers
) {
    if (points3D.size() < 6 || points2D.size() < 6) {  // Need at least 6 points for PnP
        return false;
    }

    // Camera matrix
    cv::Mat cameraMatrix = (cv::Mat_<double>(3, 3) <<
        intrinsics.fx, 0, intrinsics.cx,
        0, intrinsics.fy, intrinsics.cy,
        0, 0, 1
    );

    // No distortion (already corrected by RealSense)
    cv::Mat distCoeffs = cv::Mat::zeros(4, 1, CV_64F);

    // Use solvePnPRansac for robust estimation
    bool success = cv::solvePnPRansac(
        points3D,
        points2D,
        cameraMatrix,
        distCoeffs,
        rvec,
        tvec,
        false,                          // useExtrinsicGuess
        params_.ransacIterations,       // iterationsCount
        params_.ransacReprojThresh,     // reprojectionError
        0.99,                           // confidence
        inliers,                        // inliers
        cv::SOLVEPNP_ITERATIVE          // method
    );

    // Need at least 10 inliers for reliable pose
    return success && static_cast<int>(inliers.size()) >= 10;
}

Mat4 ORBTracker::cvToMat4(const cv::Mat& rvec, const cv::Mat& tvec) {
    cv::Mat R;
    cv::Rodrigues(rvec, R);

    Mat4 pose = Mat4::identity();

    // Copy rotation (OpenCV is row-major, our Mat4 is column-major)
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            pose.m[j * 4 + i] = static_cast<float>(R.at<double>(i, j));
        }
    }

    // Copy translation
    pose.m[12] = static_cast<float>(tvec.at<double>(0));
    pose.m[13] = static_cast<float>(tvec.at<double>(1));
    pose.m[14] = static_cast<float>(tvec.at<double>(2));

    return pose;
}

Mat4 ORBTracker::rotTransToMat4(const cv::Mat& R, const cv::Mat& t) {
    Mat4 pose = Mat4::identity();

    // Copy rotation (OpenCV is row-major, our Mat4 is column-major)
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            pose.m[j * 4 + i] = static_cast<float>(R.at<double>(i, j));
        }
    }

    // Copy translation
    pose.m[12] = static_cast<float>(t.at<double>(0));
    pose.m[13] = static_cast<float>(t.at<double>(1));
    pose.m[14] = static_cast<float>(t.at<double>(2));

    return pose;
}

float ORBTracker::getRobustDepth(const cv::Mat& depthImage, const cv::Point2f& pt, int windowSize) {
    int halfWin = windowSize / 2;
    int cx = static_cast<int>(pt.x + 0.5f);
    int cy = static_cast<int>(pt.y + 0.5f);

    std::vector<float> validDepths;
    validDepths.reserve(windowSize * windowSize);

    for (int dy = -halfWin; dy <= halfWin; dy++) {
        for (int dx = -halfWin; dx <= halfWin; dx++) {
            int x = cx + dx;
            int y = cy + dy;

            if (x < 0 || x >= depthImage.cols || y < 0 || y >= depthImage.rows) continue;

            uint16_t depthMM = depthImage.at<uint16_t>(y, x);
            float depth = depthMM * 0.001f;

            if (depth >= params_.minDepth && depth <= params_.maxDepth) {
                validDepths.push_back(depth);
            }
        }
    }

    if (validDepths.empty()) return 0.0f;

    // Return median
    std::sort(validDepths.begin(), validDepths.end());
    return validDepths[validDepths.size() / 2];
}

bool ORBTracker::estimatePoseEssential(
    const std::vector<cv::Point2f>& prevPoints2D,
    const std::vector<cv::Point2f>& currPoints2D,
    const std::vector<float>& prevDepths,
    const TSDFVolume::Intrinsics& intrinsics,
    cv::Mat& R,
    cv::Mat& t,
    std::vector<int>& inliers
) {
    if (prevPoints2D.size() < 8 || currPoints2D.size() < 8) {
        return false;
    }

    // Camera matrix
    cv::Mat K = (cv::Mat_<double>(3, 3) <<
        intrinsics.fx, 0, intrinsics.cx,
        0, intrinsics.fy, intrinsics.cy,
        0, 0, 1
    );

    // Find Essential matrix using RANSAC
    cv::Mat mask;
    cv::Mat E = cv::findEssentialMat(
        prevPoints2D, currPoints2D,
        K,
        cv::RANSAC,
        0.999,
        params_.ransacReprojThresh,
        mask
    );

    if (E.empty()) {
        std::cout << "Essential: Failed to compute E matrix" << std::endl;
        return false;
    }

    // Recover pose from Essential matrix
    cv::Mat localR, localT;
    int numInliers = cv::recoverPose(E, prevPoints2D, currPoints2D, K, localR, localT, mask);

    if (numInliers < 15) {
        std::cout << "Essential: Too few inliers: " << numInliers << std::endl;
        return false;
    }

    // Collect inlier indices and compute scale from depth
    inliers.clear();
    std::vector<float> scales;

    for (int i = 0; i < mask.rows; i++) {
        if (mask.at<uchar>(i)) {
            inliers.push_back(i);

            // Compute scale for this point
            float depth = (i < static_cast<int>(prevDepths.size())) ? prevDepths[i] : 0;
            if (depth > params_.minDepth && depth < params_.maxDepth) {
                // Backproject previous point to 3D
                float x1 = (prevPoints2D[i].x - intrinsics.cx) / intrinsics.fx * depth;
                float y1 = (prevPoints2D[i].y - intrinsics.cy) / intrinsics.fy * depth;
                float z1 = depth;

                // Transform point by rotation only (unit translation)
                cv::Mat pt1 = (cv::Mat_<double>(3, 1) << x1, y1, z1);
                cv::Mat pt1_rot = localR * pt1;

                // Project to current frame with unit translation
                cv::Mat pt2_unit = pt1_rot + localT;

                // Expected 2D position with unit translation
                double x2_unit = pt2_unit.at<double>(0) / pt2_unit.at<double>(2);
                double y2_unit = pt2_unit.at<double>(1) / pt2_unit.at<double>(2);
                double u2_unit = x2_unit * intrinsics.fx + intrinsics.cx;
                double v2_unit = y2_unit * intrinsics.fy + intrinsics.cy;

                // Actual 2D position
                double u2_actual = currPoints2D[i].x;
                double v2_actual = currPoints2D[i].y;

                // Rotation-only prediction
                double u2_rot = pt1_rot.at<double>(0) / pt1_rot.at<double>(2) * intrinsics.fx + intrinsics.cx;
                double v2_rot = pt1_rot.at<double>(1) / pt1_rot.at<double>(2) * intrinsics.fy + intrinsics.cy;

                // The difference between actual and rotation-only is due to translation
                double du_trans = u2_actual - u2_rot;
                double dv_trans = v2_actual - v2_rot;
                double du_unit = u2_unit - u2_rot;
                double dv_unit = v2_unit - v2_rot;

                // Scale is the ratio of actual translation effect to unit translation effect
                double mag_actual = std::sqrt(du_trans * du_trans + dv_trans * dv_trans);
                double mag_unit = std::sqrt(du_unit * du_unit + dv_unit * dv_unit);

                if (mag_unit > 0.1) {  // Avoid division by near-zero
                    float scale = static_cast<float>(mag_actual / mag_unit);
                    if (scale > 0.0001f && scale < 0.5f) {  // Sanity check: 0.1mm to 50cm
                        scales.push_back(scale);
                    }
                }
            }
        }
    }

    // Use median scale
    float scale = 0.001f;  // Default 1mm if no valid scales
    if (!scales.empty()) {
        std::sort(scales.begin(), scales.end());
        scale = scales[scales.size() / 2];
    }

    R = localR.clone();
    t = localT * scale;

    std::cout << "Essential: " << numInliers << " inliers, "
              << scales.size() << " scale samples, scale=" << scale * 100 << " cm, "
              << "|t|=" << cv::norm(t) * 100 << " cm" << std::endl;

    return true;
}

void ORBTracker::createDebugImage(
    const cv::Mat& currImage,
    const std::vector<cv::KeyPoint>& currKeypoints,
    const std::vector<cv::DMatch>& matches,
    const std::vector<int>& inliers
) {
    if (prevColorImage_.empty()) {
        debugImage_ = currImage.clone();
        return;
    }

    // Create side-by-side image
    cv::Mat combined;
    cv::hconcat(prevColorImage_, currImage, combined);

    // Draw center region rectangle (70% of image)
    float centerRatio = 0.7f;
    int marginX = static_cast<int>((1.0f - centerRatio) / 2.0f * prevColorImage_.cols);
    int marginY = static_cast<int>((1.0f - centerRatio) / 2.0f * prevColorImage_.rows);
    cv::Rect centerRect(marginX, marginY,
                        prevColorImage_.cols - 2 * marginX,
                        prevColorImage_.rows - 2 * marginY);
    // Draw on left image
    cv::rectangle(combined, centerRect, cv::Scalar(255, 255, 0), 2);
    // Draw on right image (offset by left image width)
    cv::Rect centerRect2(marginX + prevColorImage_.cols, marginY,
                         currImage.cols - 2 * marginX,
                         currImage.rows - 2 * marginY);
    cv::rectangle(combined, centerRect2, cv::Scalar(255, 255, 0), 2);

    // Convert inliers to set for quick lookup
    std::set<int> inlierSet(inliers.begin(), inliers.end());

    // Draw matches
    for (size_t i = 0; i < matches.size(); i++) {
        const auto& m = matches[i];

        cv::Point2f pt1 = prevKeypoints_[m.queryIdx].pt;
        cv::Point2f pt2 = currKeypoints[m.trainIdx].pt;
        pt2.x += prevColorImage_.cols;  // Offset for second image

        // Green for inliers, red for outliers
        cv::Scalar color;
        if (inlierSet.count(static_cast<int>(i)) > 0) {
            color = cv::Scalar(0, 255, 0);  // Green
        } else {
            color = cv::Scalar(0, 0, 255);  // Red
        }

        cv::line(combined, pt1, pt2, color, 1);
        cv::circle(combined, pt1, 3, color, -1);
        cv::circle(combined, pt2, 3, color, -1);
    }

    // Draw statistics
    char text[128];
    snprintf(text, sizeof(text), "Matches: %d, Inliers: %d (center 70%%)",
             static_cast<int>(matches.size()), static_cast<int>(inliers.size()));
    cv::putText(combined, text, cv::Point(10, 30),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);

    debugImage_ = combined;
}

bool ORBTracker::track(
    const cv::Mat& colorImage,
    const cv::Mat& depthImage,
    const TSDFVolume::Intrinsics& intrinsics,
    const Mat4& previousPose,
    Mat4& currentPose
) {
    // Detect features in current frame
    std::vector<cv::KeyPoint> currKeypoints;
    cv::Mat currDescriptors;
    detectAndCompute(colorImage, currKeypoints, currDescriptors);

    if (currKeypoints.empty()) {
        std::cout << "ORB: No features detected" << std::endl;
        currentPose = previousPose;
        return false;
    }

    // Get robust depths for current keypoints
    std::vector<float> currDepths;
    currDepths.reserve(currKeypoints.size());
    for (const auto& kp : currKeypoints) {
        currDepths.push_back(getRobustDepth(depthImage, kp.pt));
    }

    // First frame: initialize
    if (!initialized_) {
        prevColorImage_ = colorImage.clone();
        prevDepthImage_ = depthImage.clone();
        prevKeypoints_ = currKeypoints;
        prevDescriptors_ = currDescriptors.clone();
        prevDepths_ = currDepths;

        initialized_ = true;
        keyframePose_ = previousPose;
        keyframeCount_ = 1;
        currentPose = previousPose;

        std::cout << "ORB: Initialized with " << currKeypoints.size() << " features" << std::endl;
        return true;
    }

    // FRAME-TO-FRAME tracking: always match against previous frame
    std::vector<cv::DMatch> matches = matchFeatures(prevDescriptors_, currDescriptors);
    lastMatchCount_ = static_cast<int>(matches.size());

    bool trackingSuccess = false;
    std::vector<int> matchInliers;
    Mat4 relativeMotion = Mat4::identity();

    if (lastMatchCount_ >= params_.minMatches) {
        // Define center region (70% of image width and height)
        float centerRatio = 0.7f;
        float marginX = (1.0f - centerRatio) / 2.0f * intrinsics.width;
        float marginY = (1.0f - centerRatio) / 2.0f * intrinsics.height;
        float xMin = marginX;
        float xMax = intrinsics.width - marginX;
        float yMin = marginY;
        float yMax = intrinsics.height - marginY;

        // Extract matched 3D-2D correspondences
        // Only use keypoints within the center region for depth reference
        std::vector<cv::Point3f> pts3D;
        std::vector<cv::Point2f> pts2D;
        std::vector<int> validIndices;

        for (size_t i = 0; i < matches.size(); i++) {
            const auto& m = matches[i];
            const cv::Point2f& prevPt = prevKeypoints_[m.queryIdx].pt;
            const cv::Point2f& currPt = currKeypoints[m.trainIdx].pt;

            // Check if both points are within center region
            bool prevInCenter = (prevPt.x >= xMin && prevPt.x <= xMax &&
                                 prevPt.y >= yMin && prevPt.y <= yMax);
            bool currInCenter = (currPt.x >= xMin && currPt.x <= xMax &&
                                 currPt.y >= yMin && currPt.y <= yMax);

            if (!prevInCenter || !currInCenter) continue;

            float depth = prevDepths_[m.queryIdx];

            if (depth > params_.minDepth && depth < params_.maxDepth) {
                // Backproject previous point to 3D
                float x = (prevPt.x - intrinsics.cx) / intrinsics.fx * depth;
                float y = (prevPt.y - intrinsics.cy) / intrinsics.fy * depth;
                float z = depth;

                pts3D.push_back(cv::Point3f(x, y, z));
                pts2D.push_back(currPt);
                validIndices.push_back(static_cast<int>(i));
            }
        }

        // Use PnP for frame-to-frame pose estimation (more reliable than Essential for small motion)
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
                params_.ransacIterations,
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

                // Convert PnP result to relative motion (inverse transform)
                cv::Mat R;
                cv::Rodrigues(rvec, R);
                cv::Mat R_inv = R.t();
                cv::Mat t_inv = -R_inv * tvec;

                for (int i = 0; i < 3; i++) {
                    for (int j = 0; j < 3; j++) {
                        relativeMotion.m[j * 4 + i] = static_cast<float>(R_inv.at<double>(i, j));
                    }
                }
                relativeMotion.m[12] = static_cast<float>(t_inv.at<double>(0));
                relativeMotion.m[13] = static_cast<float>(t_inv.at<double>(1));
                relativeMotion.m[14] = static_cast<float>(t_inv.at<double>(2));

                // Validate motion magnitude
                float translation = getTranslationMagnitude(relativeMotion);
                float rotation = getRotationMagnitude(relativeMotion);

                // For frame-to-frame, expect small motion
                if (translation < 0.03f && rotation < 0.15f) {  // Max 3cm, 8.5 degrees per frame
                    // Accumulate pose: current = previous * relative
                    currentPose = previousPose * relativeMotion;
                    trackingSuccess = true;

                    float inlierRatio = static_cast<float>(pnpInliers.size()) / pts3D.size();
                    if (keyframeCount_ % 30 == 0) {
                        std::cout << "Frame-to-frame: " << pnpInliers.size() << "/" << pts3D.size()
                                  << " inliers (" << (inlierRatio * 100) << "%), "
                                  << "t=" << translation * 100 << "cm, r=" << rotation * 57.3 << "deg" << std::endl;
                    }
                } else {
                    std::cout << "Motion too large: t=" << translation * 100 << "cm, r=" << rotation * 57.3 << "deg" << std::endl;
                }
            }
        }
    }

    // Create debug visualization
    createDebugImage(colorImage, currKeypoints, matches, matchInliers);

    // ALWAYS update previous frame for frame-to-frame tracking
    prevColorImage_ = colorImage.clone();
    prevDepthImage_ = depthImage.clone();
    prevKeypoints_ = currKeypoints;
    prevDescriptors_ = currDescriptors.clone();
    prevDepths_ = currDepths;

    if (!trackingSuccess) {
        currentPose = previousPose;
        lastInlierCount_ = 0;
        std::cout << "Frame-to-frame: Tracking lost (matches=" << lastMatchCount_ << ")" << std::endl;
    }

    keyframeCount_++;
    return trackingSuccess;
}
