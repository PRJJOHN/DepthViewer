#include "TrajectoryVisualizer.hpp"
#include <cmath>

TrajectoryVisualizer::TrajectoryVisualizer(const Config& config)
    : config_(config)
{
    canvas_ = cv::Mat::zeros(config_.windowHeight, config_.windowWidth, CV_8UC3);
}

TrajectoryVisualizer::~TrajectoryVisualizer() {
    cv::destroyWindow(config_.windowName);
}

void TrajectoryVisualizer::addPose(const Mat4& pose) {
    std::lock_guard<std::mutex> lock(mutex_);
    poses_.push_back(pose);
}

void TrajectoryVisualizer::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    poses_.clear();
}

void TrajectoryVisualizer::setTrackingStatus(bool tracking, float error, int iterations) {
    isTracking_ = tracking;
    trackingError_ = error;
    trackingIterations_ = iterations;
}

cv::Point TrajectoryVisualizer::worldToPixel(float x, float z) const {
    // Center of window is origin
    // X axis goes right, Z axis goes down (top-down view)
    int px = config_.windowWidth / 2 + static_cast<int>(x / config_.metersPerPixel);
    int py = config_.windowHeight / 2 + static_cast<int>(z / config_.metersPerPixel);
    return cv::Point(px, py);
}

void TrajectoryVisualizer::drawTrajectory() {
    // Clear canvas with dark background
    canvas_ = cv::Scalar(30, 30, 30);

    // Draw grid (1cm spacing)
    cv::Scalar gridColor(50, 50, 50);
    cv::Scalar gridColor10cm(80, 80, 80);  // Brighter for 10cm lines
    int gridStep1cm = static_cast<int>(0.01f / config_.metersPerPixel);   // 1cm grid
    int gridStep10cm = static_cast<int>(0.1f / config_.metersPerPixel);   // 10cm grid

    // Draw 1cm grid (thin lines)
    for (int x = 0; x < config_.windowWidth; x += gridStep1cm) {
        cv::line(canvas_, cv::Point(x, 0), cv::Point(x, config_.windowHeight), gridColor, 1);
    }
    for (int y = 0; y < config_.windowHeight; y += gridStep1cm) {
        cv::line(canvas_, cv::Point(0, y), cv::Point(config_.windowWidth, y), gridColor, 1);
    }
    // Draw 10cm grid (thicker lines)
    for (int x = 0; x < config_.windowWidth; x += gridStep10cm) {
        cv::line(canvas_, cv::Point(x, 0), cv::Point(x, config_.windowHeight), gridColor10cm, 1);
    }
    for (int y = 0; y < config_.windowHeight; y += gridStep10cm) {
        cv::line(canvas_, cv::Point(0, y), cv::Point(config_.windowWidth, y), gridColor10cm, 1);
    }

    // Draw origin (start position)
    cv::Point origin = worldToPixel(0, 0);
    cv::circle(canvas_, origin, 10, cv::Scalar(0, 255, 0), -1);  // Green filled circle
    cv::putText(canvas_, "Start", cv::Point(origin.x + 12, origin.y - 12),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 0), 2);

    std::lock_guard<std::mutex> lock(mutex_);

    if (poses_.empty()) {
        // Draw status text
        cv::putText(canvas_, "No poses yet", cv::Point(10, 35),
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
        return;
    }

    // Draw trajectory path
    for (size_t i = 1; i < poses_.size(); i++) {
        Vec3 p1 = poses_[i - 1].getTranslation();
        Vec3 p2 = poses_[i].getTranslation();

        cv::Point pt1 = worldToPixel(p1.x, p1.z);
        cv::Point pt2 = worldToPixel(p2.x, p2.z);

        // Color gradient from blue (old) to red (new)
        float t = static_cast<float>(i) / poses_.size();
        cv::Scalar color(255 * (1 - t), 100, 255 * t);  // Blue to red

        cv::line(canvas_, pt1, pt2, color, 3);
    }

    // Draw all pose positions as small circles
    for (size_t i = 0; i < poses_.size(); i++) {
        Vec3 p = poses_[i].getTranslation();
        cv::Point pt = worldToPixel(p.x, p.z);

        float t = static_cast<float>(i) / poses_.size();
        cv::Scalar color(255 * (1 - t), 100, 255 * t);

        cv::circle(canvas_, pt, 4, color, -1);
    }

    // Draw current camera position and direction
    if (!poses_.empty()) {
        const Mat4& currentPose = poses_.back();
        Vec3 pos = currentPose.getTranslation();
        Vec3 forward = currentPose.getColumn(2);  // Z axis is forward

        cv::Point camPos = worldToPixel(pos.x, pos.z);

        // Draw camera as a larger circle
        cv::circle(canvas_, camPos, 8, cv::Scalar(0, 255, 255), -1);  // Yellow

        // Draw direction arrow
        float arrowLen = 0.05f;  // 5cm arrow
        cv::Point arrowEnd = worldToPixel(pos.x + forward.x * arrowLen,
                                           pos.z + forward.z * arrowLen);
        cv::arrowedLine(canvas_, camPos, arrowEnd, cv::Scalar(0, 255, 255), 3);
    }

    // Draw status info
    std::string statusText = isTracking_ ? "Tracking" : "Lost";
    cv::Scalar statusColor = isTracking_ ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
    cv::putText(canvas_, statusText, cv::Point(10, 30),
                cv::FONT_HERSHEY_SIMPLEX, 0.8, statusColor, 2);

    // Draw pose count
    std::string countText = "Poses: " + std::to_string(poses_.size());
    cv::putText(canvas_, countText, cv::Point(10, 60),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);

    // Draw error if tracking
    if (isTracking_ && trackingError_ > 0) {
        char errorText[64];
        snprintf(errorText, sizeof(errorText), "Error: %.4f", trackingError_);
        cv::putText(canvas_, errorText, cv::Point(10, 85),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1);
    }

    // Draw 6DoF pose info
    if (!poses_.empty()) {
        const Mat4& pose = poses_.back();
        Vec3 pos = pose.getTranslation();

        // Extract Euler angles (Roll, Pitch, Yaw) from rotation matrix
        // Rotation matrix columns: R = [r0 r1 r2], rows indexed as m[col*4 + row]
        // Using ZYX convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
        float r00 = pose.m[0], r01 = pose.m[4], r02 = pose.m[8];
        float r10 = pose.m[1], r11 = pose.m[5], r12 = pose.m[9];
        float r20 = pose.m[2], r21 = pose.m[6], r22 = pose.m[10];

        float pitch = std::asin(-r20);  // Pitch (rotation around Y)
        float roll, yaw;

        if (std::abs(r20) < 0.999f) {
            roll = std::atan2(r21, r22);   // Roll (rotation around X)
            yaw = std::atan2(r10, r00);    // Yaw (rotation around Z)
        } else {
            // Gimbal lock
            roll = std::atan2(-r12, r11);
            yaw = 0;
        }

        // Convert to degrees
        float rollDeg = roll * 180.0f / 3.14159f;
        float pitchDeg = pitch * 180.0f / 3.14159f;
        float yawDeg = yaw * 180.0f / 3.14159f;

        // Draw 6DoF info box
        int boxY = config_.windowHeight - 85;
        cv::rectangle(canvas_, cv::Point(5, boxY - 5), cv::Point(220, config_.windowHeight - 5),
                      cv::Scalar(50, 50, 50), -1);

        // Position
        char posText[64];
        snprintf(posText, sizeof(posText), "X:%.1f Y:%.1f Z:%.1f cm",
                 pos.x * 100.0f, pos.y * 100.0f, pos.z * 100.0f);
        cv::putText(canvas_, posText, cv::Point(10, boxY + 15),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(100, 255, 100), 1);

        // Rotation
        char rotText[64];
        snprintf(rotText, sizeof(rotText), "R:%.1f P:%.1f Y:%.1f deg",
                 rollDeg, pitchDeg, yawDeg);
        cv::putText(canvas_, rotText, cv::Point(10, boxY + 35),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(100, 200, 255), 1);

        // Inlier count
        char inlierText[64];
        snprintf(inlierText, sizeof(inlierText), "Inliers: %d", trackingIterations_);
        cv::putText(canvas_, inlierText, cv::Point(10, boxY + 55),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1);
    }

    // Draw scale reference (1cm)
    int scalePixels = static_cast<int>(0.01f / config_.metersPerPixel);  // 1cm
    cv::line(canvas_, cv::Point(config_.windowWidth - 20 - scalePixels, config_.windowHeight - 30),
             cv::Point(config_.windowWidth - 20, config_.windowHeight - 30),
             cv::Scalar(255, 255, 255), 2);
    cv::putText(canvas_, "1cm", cv::Point(config_.windowWidth - 20 - scalePixels, config_.windowHeight - 35),
                cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);
}

void TrajectoryVisualizer::update() {
    drawTrajectory();
    cv::imshow(config_.windowName, canvas_);
}
