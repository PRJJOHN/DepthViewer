#pragma once

#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
#include "Math.hpp"
#include "TSDFVolume.hpp"

class StereoTracker {
public:
    struct Params {
        int maxFeatures = 2000;
        int minMatches = 30;
        float ransacReprojThresh = 2.0f;
        float maxDepth = 2.0f;
        float minDepth = 0.2f;
        float maxTranslationPerFrame = 0.05f;  // 5cm
        float maxRotationPerFrame = 0.2f;       // ~11 degrees
    };

    struct StereoIntrinsics {
        float fx, fy, cx, cy;
        float baseline;  // Distance between left and right cameras
        int width, height;
    };

    StereoTracker(const Params& params = Params());
    ~StereoTracker() = default;

    // Track camera pose using stereo IR images
    bool track(
        const cv::Mat& irLeft,
        const cv::Mat& irRight,
        const cv::Mat& depthImage,  // For validation
        const StereoIntrinsics& intrinsics,
        const Mat4& previousPose,
        Mat4& currentPose
    );

    void reset();

    // Getters
    cv::Mat getDebugImage() const { return debugImage_; }
    int getLastMatchCount() const { return lastMatchCount_; }
    int getLastInlierCount() const { return lastInlierCount_; }
    int getLastStereoPoints() const { return lastStereoPoints_; }
    bool isInitialized() const { return initialized_; }

private:
    Params params_;
    cv::Ptr<cv::ORB> orb_;
    cv::Ptr<cv::BFMatcher> matcher_;

    // Previous frame data
    cv::Mat prevLeftImage_;
    std::vector<cv::KeyPoint> prevKeypoints_;
    cv::Mat prevDescriptors_;
    std::vector<cv::Point3f> prevPoints3D_;  // Triangulated 3D points

    // State
    bool initialized_ = false;
    int lastMatchCount_ = 0;
    int lastInlierCount_ = 0;
    int lastStereoPoints_ = 0;
    int frameCount_ = 0;
    cv::Mat debugImage_;

    // Stereo matching and triangulation
    std::vector<cv::Point3f> triangulatePoints(
        const std::vector<cv::KeyPoint>& leftKeypoints,
        const cv::Mat& leftDescriptors,
        const cv::Mat& irRight,
        const StereoIntrinsics& intrinsics
    );

    // Feature detection
    void detectAndCompute(
        const cv::Mat& image,
        std::vector<cv::KeyPoint>& keypoints,
        cv::Mat& descriptors
    );

    // Feature matching
    std::vector<cv::DMatch> matchFeatures(
        const cv::Mat& desc1,
        const cv::Mat& desc2
    );

    // Motion validation
    float getTranslationMagnitude(const Mat4& pose);
    float getRotationMagnitude(const Mat4& pose);
};
