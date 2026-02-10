#pragma once

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <thread>
#include <atomic>
#include <functional>
#include <vector>
#include <mutex>

using PointCloudCallback = std::function<void(const std::vector<float>&, const std::vector<float>&)>;
using TSDFDataCallback = std::function<void(const uint16_t* depthData, const uint8_t* colorData, int width, int height)>;
using FrameCallback = std::function<void(const cv::Mat& colorImage, const cv::Mat& depthImage)>;
using StereoFrameCallback = std::function<void(const cv::Mat& colorImage, const cv::Mat& depthImage,
                                                const cv::Mat& irLeft, const cv::Mat& irRight)>;

class CameraCapture {
public:
    CameraCapture();
    ~CameraCapture();

    bool init();
    void start(PointCloudCallback callback);
    void stop();

    // Set TSDF data callback (receives raw depth and color data)
    void setTSDFCallback(TSDFDataCallback callback) { tsdfCallback = callback; }

    // Set frame callback (receives cv::Mat images)
    void setFrameCallback(FrameCallback callback) { frameCallback = callback; }

    // Set stereo frame callback (receives color, depth, and both IR images)
    void setStereoFrameCallback(StereoFrameCallback callback) { stereoFrameCallback = callback; }

    bool isRunning() const { return running; }

    // Get camera intrinsics (thread-safe)
    bool getDepthIntrinsics(rs2_intrinsics& intrinsics) const;
    bool getColorIntrinsics(rs2_intrinsics& intrinsics) const;
    bool getIRIntrinsics(rs2_intrinsics& intrinsics) const;
    float getIRBaseline() const { return irBaseline_; }
    bool hasIntrinsics() const { return intrinsicsReady_; }

private:
    rs2::pipeline pipe;
    rs2::config cfg;

    std::thread captureThread;
    std::atomic<bool> running{false};

    PointCloudCallback pointcloudCallback;
    TSDFDataCallback tsdfCallback;
    FrameCallback frameCallback;
    StereoFrameCallback stereoFrameCallback;

    // Intrinsics storage
    mutable std::mutex intrinsicsMutex_;
    rs2_intrinsics depthIntrinsics_;
    rs2_intrinsics colorIntrinsics_;
    rs2_intrinsics irIntrinsics_;
    float irBaseline_ = 0.05f;  // Default ~5cm baseline
    std::atomic<bool> intrinsicsReady_{false};

    void captureLoop();
};
