#pragma once

#include <opencv2/opencv.hpp>
#include <vector>
#include <mutex>
#include "Math.hpp"

class TrajectoryVisualizer {
public:
    struct Config {
        int windowWidth = 400;
        int windowHeight = 400;
        float metersPerPixel = 0.005f;  // 5mm per pixel
        std::string windowName = "Camera Trajectory (Top View)";
    };

    TrajectoryVisualizer(const Config& config = Config());
    ~TrajectoryVisualizer();

    // Add a new camera pose
    void addPose(const Mat4& pose);

    // Clear all poses
    void clear();

    // Update visualization (call from main thread)
    void update();

    // Set tracking status for display
    void setTrackingStatus(bool tracking, float error = 0.0f, int iterations = 0);

private:
    Config config_;
    std::vector<Mat4> poses_;
    std::mutex mutex_;

    bool isTracking_ = false;
    float trackingError_ = 0.0f;
    int trackingIterations_ = 0;

    cv::Mat canvas_;

    void drawTrajectory();
    cv::Point worldToPixel(float x, float z) const;
};
