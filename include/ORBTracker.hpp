#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
#include "Math.hpp"
#include "TSDFVolume.hpp"

class ORBTracker {
public:
    struct Params {
        int maxFeatures = 2000;           // Maximum ORB features
        int minMatches = 30;              // Minimum matches for valid tracking
        float matchRatioThresh = 0.8f;    // Lowe's ratio test threshold (unused with cross-check)
        int ransacIterations = 1000;      // RANSAC iterations for PnP
        float ransacReprojThresh = 3.0f;  // RANSAC reprojection threshold (pixels)
        float maxDepth = 1.5f;            // Maximum depth for 3D points (meters)
        float minDepth = 0.2f;            // Minimum depth for 3D points (meters)

        // Motion sanity check
        float maxTranslationPerFrame = 0.10f;  // Max 10cm per frame
        float maxRotationPerFrame = 0.3f;      // Max ~17 degrees per frame

        // Keyframe strategy
        float keyframeTranslationThresh = 0.02f;  // 2cm minimum motion for keyframe
        float keyframeRotationThresh = 0.05f;     // ~3 degrees minimum rotation
    };

    ORBTracker(const Params& params = Params());
    ~ORBTracker() = default;

    // Track camera pose from current frame
    // Returns true if tracking successful
    bool track(
        const cv::Mat& colorImage,
        const cv::Mat& depthImage,         // CV_16UC1, depth in mm
        const TSDFVolume::Intrinsics& intrinsics,
        const Mat4& previousPose,
        Mat4& currentPose
    );

    // Reset tracker (call when tracking lost or starting new sequence)
    void reset();

    // Get debug visualization
    cv::Mat getDebugImage() const { return debugImage_; }

    // Get tracking statistics
    int getLastMatchCount() const { return lastMatchCount_; }
    int getLastInlierCount() const { return lastInlierCount_; }
    bool isInitialized() const { return initialized_; }
    int getKeyframeCount() const { return keyframeCount_; }

private:
    Params params_;
    cv::Ptr<cv::ORB> orb_;
    cv::Ptr<cv::BFMatcher> matcher_;

    // Previous frame data
    cv::Mat prevColorImage_;
    cv::Mat prevDepthImage_;
    std::vector<cv::KeyPoint> prevKeypoints_;
    cv::Mat prevDescriptors_;
    std::vector<cv::Point3f> prevPoints3D_;
    std::vector<float> prevDepths_;  // Robust depth values at keypoints

    // State
    bool initialized_ = false;
    int lastMatchCount_ = 0;
    int lastInlierCount_ = 0;
    cv::Mat debugImage_;

    // Keyframe tracking
    Mat4 keyframePose_;           // Pose when keyframe was taken
    int keyframeCount_ = 0;
    Mat4 accumulatedMotion_;      // Motion since last keyframe

    // Helper functions
    void detectAndCompute(
        const cv::Mat& colorImage,
        std::vector<cv::KeyPoint>& keypoints,
        cv::Mat& descriptors
    );

    std::vector<cv::Point3f> backproject(
        const std::vector<cv::KeyPoint>& keypoints,
        const cv::Mat& depthImage,
        const TSDFVolume::Intrinsics& intrinsics
    );

    std::vector<cv::DMatch> matchFeatures(
        const cv::Mat& desc1,
        const cv::Mat& desc2
    );

    bool estimatePose(
        const std::vector<cv::Point3f>& points3D,
        const std::vector<cv::Point2f>& points2D,
        const TSDFVolume::Intrinsics& intrinsics,
        cv::Mat& rvec,
        cv::Mat& tvec,
        std::vector<int>& inliers
    );

    // Essential Matrix based pose estimation (more robust to depth noise)
    bool estimatePoseEssential(
        const std::vector<cv::Point2f>& prevPoints2D,
        const std::vector<cv::Point2f>& currPoints2D,
        const std::vector<float>& prevDepths,  // For scale recovery
        const TSDFVolume::Intrinsics& intrinsics,
        cv::Mat& R,
        cv::Mat& t,
        std::vector<int>& inliers
    );

    // Get robust depth at keypoint (median in neighborhood)
    float getRobustDepth(const cv::Mat& depthImage, const cv::Point2f& pt, int windowSize = 5);

    Mat4 cvToMat4(const cv::Mat& rvec, const cv::Mat& tvec);
    Mat4 rotTransToMat4(const cv::Mat& R, const cv::Mat& t);
    void createDebugImage(
        const cv::Mat& currImage,
        const std::vector<cv::KeyPoint>& currKeypoints,
        const std::vector<cv::DMatch>& matches,
        const std::vector<int>& inliers
    );

    // Motion validation
    bool isMotionValid(const Mat4& relativeMotion);
    float getTranslationMagnitude(const Mat4& pose);
    float getRotationMagnitude(const Mat4& pose);
    bool shouldUpdateKeyframe(const Mat4& relativeMotion);
};
