#include "CameraCapture.hpp"
#include <iostream>

CameraCapture::CameraCapture() {
    memset(&depthIntrinsics_, 0, sizeof(depthIntrinsics_));
    memset(&colorIntrinsics_, 0, sizeof(colorIntrinsics_));
    memset(&irIntrinsics_, 0, sizeof(irIntrinsics_));
}

CameraCapture::~CameraCapture() {
    stop();
}

bool CameraCapture::getDepthIntrinsics(rs2_intrinsics& intrinsics) const {
    if (!intrinsicsReady_) return false;
    std::lock_guard<std::mutex> lock(intrinsicsMutex_);
    intrinsics = depthIntrinsics_;
    return true;
}

bool CameraCapture::getColorIntrinsics(rs2_intrinsics& intrinsics) const {
    if (!intrinsicsReady_) return false;
    std::lock_guard<std::mutex> lock(intrinsicsMutex_);
    intrinsics = colorIntrinsics_;
    return true;
}

bool CameraCapture::getIRIntrinsics(rs2_intrinsics& intrinsics) const {
    if (!intrinsicsReady_) return false;
    std::lock_guard<std::mutex> lock(intrinsicsMutex_);
    intrinsics = irIntrinsics_;
    return true;
}

bool CameraCapture::init() {
    std::cout << "Initializing RealSense camera..." << std::endl;

    try {
        // Configure streams
        cfg.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
        cfg.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 30);
        // Enable both IR streams for stereo visual odometry
        cfg.enable_stream(RS2_STREAM_INFRARED, 1, 640, 480, RS2_FORMAT_Y8, 30);  // Left IR
        cfg.enable_stream(RS2_STREAM_INFRARED, 2, 640, 480, RS2_FORMAT_Y8, 30);  // Right IR

        std::cout << "RealSense camera configured successfully (with stereo IR)!" << std::endl;
        return true;
    } catch (const rs2::error& e) {
        std::cerr << "RealSense error: " << e.what() << std::endl;
        return false;
    }
}

void CameraCapture::start(PointCloudCallback callback) {
    if (running) {
        std::cerr << "Camera capture already running!" << std::endl;
        return;
    }

    pointcloudCallback = callback;
    running = true;

    captureThread = std::thread(&CameraCapture::captureLoop, this);

    std::cout << "Camera capture started" << std::endl;
}

void CameraCapture::stop() {
    if (!running) {
        return;
    }

    running = false;

    if (captureThread.joinable()) {
        captureThread.join();
    }

    std::cout << "Camera capture stopped" << std::endl;
}

void CameraCapture::captureLoop() {
    try {
        // Start pipeline
        rs2::pipeline_profile profile = pipe.start(cfg);

        // Get depth scale
        auto depth_sensor = profile.get_device().first<rs2::depth_sensor>();
        float depth_scale = depth_sensor.get_depth_scale();

        // Get and store intrinsics
        {
            std::lock_guard<std::mutex> lock(intrinsicsMutex_);
            auto depth_stream = profile.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
            auto color_stream = profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();
            auto ir_left_stream = profile.get_stream(RS2_STREAM_INFRARED, 1).as<rs2::video_stream_profile>();
            auto ir_right_stream = profile.get_stream(RS2_STREAM_INFRARED, 2).as<rs2::video_stream_profile>();

            depthIntrinsics_ = depth_stream.get_intrinsics();
            colorIntrinsics_ = color_stream.get_intrinsics();
            irIntrinsics_ = ir_left_stream.get_intrinsics();

            // Get stereo baseline from extrinsics
            rs2_extrinsics extrinsics = ir_left_stream.get_extrinsics_to(ir_right_stream);
            irBaseline_ = std::abs(extrinsics.translation[0]);  // Baseline is X translation

            intrinsicsReady_ = true;

            std::cout << "Depth intrinsics: " << depthIntrinsics_.width << "x" << depthIntrinsics_.height
                      << ", fx=" << depthIntrinsics_.fx << ", fy=" << depthIntrinsics_.fy << std::endl;
            std::cout << "IR intrinsics: " << irIntrinsics_.width << "x" << irIntrinsics_.height
                      << ", fx=" << irIntrinsics_.fx << ", baseline=" << irBaseline_ * 1000 << "mm" << std::endl;
        }

        // Align depth to color
        rs2::align align_to_color(RS2_STREAM_COLOR);

        // Point cloud object
        rs2::pointcloud pc;
        rs2::points points;

        std::cout << "RealSense pipeline started successfully!" << std::endl;

        while (running) {
            // Wait for frames
            rs2::frameset frames = pipe.wait_for_frames();

            // Align depth to color
            frames = align_to_color.process(frames);

            // Get frames
            rs2::video_frame color_frame = frames.get_color_frame();
            rs2::depth_frame depth_frame = frames.get_depth_frame();

            if (!color_frame || !depth_frame) continue;

            // Display color image using OpenCV
            cv::Mat color_image(
                cv::Size(color_frame.get_width(), color_frame.get_height()),
                CV_8UC3,
                (void*)color_frame.get_data(),
                cv::Mat::AUTO_STEP
            );

            cv::imshow("RealSense Color", color_image);
            if (cv::waitKey(1) == 27) { // ESC key
                running = false;
                break;
            }

            // Generate point cloud
            pc.map_to(color_frame);
            points = pc.calculate(depth_frame);

            // Prepare point cloud data
            auto vertices_ptr = points.get_vertices();
            auto texture_ptr = points.get_texture_coordinates();
            int point_count = points.size();

            std::vector<float> vertices;
            std::vector<float> colors;
            vertices.reserve(point_count * 3);
            colors.reserve(point_count * 3);

            for (int i = 0; i < point_count; i++) {
                if (vertices_ptr[i].z > 0.1f && vertices_ptr[i].z < 5.0f) {
                    // Add vertex
                    vertices.push_back(vertices_ptr[i].x);
                    vertices.push_back(vertices_ptr[i].y);
                    vertices.push_back(vertices_ptr[i].z);

                    // Get color from texture coordinates
                    int x = std::min(std::max(int(texture_ptr[i].u * color_frame.get_width()), 0), color_frame.get_width() - 1);
                    int y = std::min(std::max(int(texture_ptr[i].v * color_frame.get_height()), 0), color_frame.get_height() - 1);
                    int idx = (y * color_frame.get_width() + x) * 3;

                    const uint8_t* color_data = (const uint8_t*)color_frame.get_data();
                    // Normalize colors to 0-1 range
                    colors.push_back(color_data[idx + 2] / 255.0f); // R
                    colors.push_back(color_data[idx + 1] / 255.0f); // G
                    colors.push_back(color_data[idx] / 255.0f);     // B
                }
            }

            // Call callback with point cloud data
            if (pointcloudCallback) {
                pointcloudCallback(vertices, colors);
            }

            // Call TSDF callback with raw depth and color data
            if (tsdfCallback) {
                const uint16_t* depth_data = reinterpret_cast<const uint16_t*>(depth_frame.get_data());
                const uint8_t* color_data = reinterpret_cast<const uint8_t*>(color_frame.get_data());
                tsdfCallback(depth_data, color_data, depth_frame.get_width(), depth_frame.get_height());
            }

            // Call frame callback with cv::Mat images
            if (frameCallback) {
                cv::Mat depth_mat(
                    cv::Size(depth_frame.get_width(), depth_frame.get_height()),
                    CV_16UC1,
                    (void*)depth_frame.get_data(),
                    cv::Mat::AUTO_STEP
                );
                frameCallback(color_image, depth_mat);
            }

            // Call stereo frame callback with IR images
            if (stereoFrameCallback) {
                rs2::video_frame ir_left_frame = frames.get_infrared_frame(1);
                rs2::video_frame ir_right_frame = frames.get_infrared_frame(2);

                if (ir_left_frame && ir_right_frame) {
                    cv::Mat depth_mat(
                        cv::Size(depth_frame.get_width(), depth_frame.get_height()),
                        CV_16UC1,
                        (void*)depth_frame.get_data(),
                        cv::Mat::AUTO_STEP
                    );
                    cv::Mat ir_left(
                        cv::Size(ir_left_frame.get_width(), ir_left_frame.get_height()),
                        CV_8UC1,
                        (void*)ir_left_frame.get_data(),
                        cv::Mat::AUTO_STEP
                    );
                    cv::Mat ir_right(
                        cv::Size(ir_right_frame.get_width(), ir_right_frame.get_height()),
                        CV_8UC1,
                        (void*)ir_right_frame.get_data(),
                        cv::Mat::AUTO_STEP
                    );
                    stereoFrameCallback(color_image, depth_mat, ir_left, ir_right);
                }
            }
        }

        pipe.stop();
        cv::destroyAllWindows();

    } catch (const rs2::error& e) {
        std::cerr << "RealSense error in capture loop: " << e.what() << std::endl;
        running = false;
    } catch (const std::exception& e) {
        std::cerr << "Error in capture loop: " << e.what() << std::endl;
        running = false;
    }
}
