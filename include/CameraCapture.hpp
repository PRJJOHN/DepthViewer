#pragma once

#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <thread>
#include <atomic>
#include <functional>
#include <vector>
#include <mutex>

using PointCloudCallback = std::function<void(const std::vector<float>&, const std::vector<float>&)>;

class CameraCapture {
public:
    CameraCapture();
    ~CameraCapture();

    bool init();
    void start(PointCloudCallback callback);
    void stop();

    bool isRunning() const { return running; }

    // Get camera intrinsics (thread-safe)
    bool getDepthIntrinsics(rs2_intrinsics& intrinsics) const;
    bool getColorIntrinsics(rs2_intrinsics& intrinsics) const;
    bool hasIntrinsics() const { return intrinsicsReady_; }

private:
    rs2::pipeline pipe;
    rs2::config cfg;

    std::thread captureThread;
    std::atomic<bool> running{false};

    PointCloudCallback pointcloudCallback;

    // Intrinsics storage
    mutable std::mutex intrinsicsMutex_;
    rs2_intrinsics depthIntrinsics_;
    rs2_intrinsics colorIntrinsics_;
    std::atomic<bool> intrinsicsReady_{false};

    void captureLoop();
};
