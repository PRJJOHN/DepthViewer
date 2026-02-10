#include "Application.hpp"
#include "Math.hpp"
#include <iostream>
#include <cmath>
#include <chrono>

Application::Application() = default;
Application::~Application() = default;

bool Application::init() {
    std::cout << "Initializing application..." << std::endl;

    // Create window
    window = std::make_unique<SDLWindow>();
    if (!window->init("RealSense Point Cloud Viewer - OpenGL 4.6", 1280, 720)) {
        std::cerr << "Failed to initialize window" << std::endl;
        return false;
    }

    // Create renderer
    renderer = std::make_unique<Renderer>();
    if (!renderer->init()) {
        std::cerr << "Failed to initialize renderer" << std::endl;
        return false;
    }

    // Create camera capture
    cameraCapture = std::make_unique<CameraCapture>();
    if (!cameraCapture->init()) {
        std::cerr << "Failed to initialize camera" << std::endl;
        return false;
    }

    // Start camera capture with callback
    cameraCapture->start([this](const std::vector<float>& vertices, const std::vector<float>& colors) {
        renderer->updatePointCloud(vertices, colors);
    });

    // Initialize ORB tracker with RGB + Depth (30cm to 1m range)
    ORBTracker::Params orbParams;
    orbParams.maxFeatures = 2000;
    orbParams.minMatches = 30;
    orbParams.ransacIterations = 500;
    orbParams.ransacReprojThresh = 2.0f;
    orbParams.minDepth = 0.3f;   // 30cm minimum depth
    orbParams.maxDepth = 1.0f;   // 1m maximum depth
    orbTracker_ = std::make_unique<ORBTracker>(orbParams);

    // ICP tracker for Frame-to-Model refinement (static scene assumption)
    ICPTracker::Params icpParams;
    icpParams.maxIterations = 10;
    icpParams.distanceThreshold = 0.03f;  // 3cm max correspondence distance
    icpParams.convergenceThreshold = 1e-6f;
    icpTracker_ = std::make_unique<ICPTracker>(icpParams);

    currentCameraPose_ = Mat4::identity();

    // Initialize trajectory visualizer
    TrajectoryVisualizer::Config trajConfig;
    trajConfig.windowWidth = 500;
    trajConfig.windowHeight = 500;
    trajConfig.metersPerPixel = 0.002f;  // 2mm per pixel
    trajectoryVis_ = std::make_unique<TrajectoryVisualizer>(trajConfig);

    // Set up RGB frame callback with depth-assisted tracking (30cm-1m)
    cameraCapture->setFrameCallback([this](const cv::Mat& colorImage, const cv::Mat& depthImage) {
        if (!fusionEnabled_ || !tsdfVolume_) return;

        std::lock_guard<std::mutex> lock(tsdfMutex_);

        // Get color camera intrinsics
        rs2_intrinsics color_intrinsics;
        if (!cameraCapture->getColorIntrinsics(color_intrinsics)) return;

        TSDFVolume::Intrinsics intrinsics;
        intrinsics.width = color_intrinsics.width;
        intrinsics.height = color_intrinsics.height;
        intrinsics.fx = color_intrinsics.fx;
        intrinsics.fy = color_intrinsics.fy;
        intrinsics.cx = color_intrinsics.ppx;
        intrinsics.cy = color_intrinsics.ppy;

        Mat4 cameraPose;

        // Use RGB + Depth ORB tracking
        Mat4 newPose;
        bool trackingSuccess = orbTracker_->track(
            colorImage, depthImage, intrinsics,
            currentCameraPose_, newPose
        );

        // Confidence check
        int inlierCount = orbTracker_->getLastInlierCount();
        int matchCount = orbTracker_->getLastMatchCount();
        bool highConfidence = trackingSuccess && (inlierCount >= 20) &&
                              (matchCount > 0 && (float)inlierCount / matchCount > 0.3f);

        if (trackingSuccess) {
            cameraPose = newPose;

            // Frame-to-Model ICP refinement (static scene assumption)
            // Only refine after we have enough frames integrated into TSDF
            if (fusionFrameCount_ > 20 && icpTracker_) {
                const uint16_t* rawDepth = reinterpret_cast<const uint16_t*>(depthImage.data);
                Mat4 refinedPose;

                if (icpTracker_->align(rawDepth, intrinsics, *tsdfVolume_, cameraPose, refinedPose)) {
                    // Check if ICP result is reasonable
                    Vec3 featurePos = cameraPose.getTranslation();
                    Vec3 icpPos = refinedPose.getTranslation();
                    float posDiff = std::sqrt(
                        (featurePos.x - icpPos.x) * (featurePos.x - icpPos.x) +
                        (featurePos.y - icpPos.y) * (featurePos.y - icpPos.y) +
                        (featurePos.z - icpPos.z) * (featurePos.z - icpPos.z)
                    );

                    // Accept ICP refinement if within 1.5cm of feature tracking result
                    if (posDiff < 0.015f) {
                        cameraPose = refinedPose;
                        if (fusionFrameCount_ % 30 == 0) {
                            std::cout << "ICP refined: " << posDiff * 1000 << " mm adjustment" << std::endl;
                        }
                    }
                }
            }

            currentCameraPose_ = cameraPose;

            // Update trajectory visualizer
            trajectoryVis_->setTrackingStatus(true, 0, inlierCount);
            trajectoryVis_->addPose(cameraPose);
        } else {
            cameraPose = currentCameraPose_;
            trajectoryVis_->setTrackingStatus(false);
            if (fusionFrameCount_ > 0) {
                std::cout << "ORB tracking lost (frame " << fusionFrameCount_ << ")" << std::endl;
            }
        }

        // Show ORB debug image
        cv::Mat debugImg = orbTracker_->getDebugImage();
        if (!debugImg.empty()) {
            cv::imshow("ORB Tracking", debugImg);
        }

        // Only integrate frames with high confidence tracking
        if (!highConfidence) {
            fusionFrameCount_++;
            renderer->getCameraVisualizer().updateCamera(cameraPose, color_intrinsics);
            if (fusionFrameCount_ % 5 == 0) {
                renderer->getCameraVisualizer().addPoseToTrajectory(cameraPose);
            }
            return;
        }

        // Filter depth
        cv::Mat depthMedian;
        cv::medianBlur(depthImage, depthMedian, 5);

        cv::Mat depthFloat;
        depthMedian.convertTo(depthFloat, CV_32F);

        cv::Mat depthBilateral;
        cv::bilateralFilter(depthFloat, depthBilateral, 7, 50, 7);

        cv::Mat depthFiltered;
        depthBilateral.convertTo(depthFiltered, CV_16UC1);

        // Integrate into TSDF
        const uint16_t* depthData = reinterpret_cast<const uint16_t*>(depthFiltered.data);
        const uint8_t* colorData = colorImage.data;
        tsdfVolume_->integrate(depthData, colorData, intrinsics, cameraPose);
        fusionFrameCount_++;

        // Update visualizers
        renderer->getCameraVisualizer().updateCamera(cameraPose, color_intrinsics);
        if (fusionFrameCount_ % 5 == 0) {
            renderer->getCameraVisualizer().addPoseToTrajectory(cameraPose);
        }
    });

    // Initialize TSDF volume
    initTSDFVolume();

    // Initialize camera visualizer at origin with default intrinsics
    initCameraVisualizer();

    std::cout << "Application initialized successfully!" << std::endl;
    return true;
}

void Application::run() {
    std::cout << "Starting main loop..." << std::endl;
    std::cout << "\nControls:" << std::endl;
    std::cout << "  - Left Mouse Drag:  Rotate point cloud" << std::endl;
    std::cout << "  - Right Mouse Drag: Pan (translate)" << std::endl;
    std::cout << "  - Mouse Wheel:      Zoom in/out" << std::endl;
    std::cout << "  - V:                Toggle camera frustum visibility" << std::endl;
    std::cout << "  - T:                Toggle camera trajectory visibility" << std::endl;
    std::cout << "  - F:                Toggle TSDF fusion (start/stop)" << std::endl;
    std::cout << "  - M:                Extract mesh from TSDF" << std::endl;
    std::cout << "  - R:                Reset TSDF volume" << std::endl;
    std::cout << "  - P:                Toggle point cloud visibility" << std::endl;
    std::cout << "  - W:                Toggle mesh wireframe mode" << std::endl;
    std::cout << "  - ESC:              Exit" << std::endl;
    std::cout << std::endl;

    while (isRunning) {
        handleEvents();
        update();
        render();
    }
}

void Application::cleanup() {
    std::cout << "Cleaning up..." << std::endl;

    if (cameraCapture) {
        cameraCapture->stop();
    }

    if (renderer) {
        renderer->cleanup();
    }

    if (window) {
        window->cleanup();
    }

    std::cout << "Cleanup complete" << std::endl;
}

void Application::handleEvents() {
    SDL_Event event;
    static bool leftMouseDown = false;
    static bool rightMouseDown = false;
    static int lastX = 0, lastY = 0;

    while (SDL_PollEvent(&event)) {
        switch (event.type) {
            case SDL_QUIT:
                isRunning = false;
                break;

            case SDL_KEYDOWN:
                if (event.key.keysym.sym == SDLK_ESCAPE) {
                    isRunning = false;
                } else if (event.key.keysym.sym == SDLK_v) {
                    // Toggle camera visualizer
                    bool enabled = !renderer->isCameraVisualizerEnabled();
                    renderer->setCameraVisualizerEnabled(enabled);
                    std::cout << "Camera visualizer: " << (enabled ? "ON" : "OFF") << std::endl;
                } else if (event.key.keysym.sym == SDLK_t) {
                    // Toggle trajectory visibility
                    static bool trajectoryVisible = true;
                    trajectoryVisible = !trajectoryVisible;
                    renderer->getCameraVisualizer().setTrajectoryVisible(trajectoryVisible);
                    std::cout << "Camera trajectory: " << (trajectoryVisible ? "ON" : "OFF") << std::endl;
                } else if (event.key.keysym.sym == SDLK_f) {
                    // Toggle TSDF fusion
                    fusionEnabled_ = !fusionEnabled_;
                    if (fusionEnabled_) {
                        fusionFrameCount_ = 0;
                        std::cout << "TSDF fusion: STARTED" << std::endl;
                    } else {
                        std::cout << "TSDF fusion: STOPPED (integrated " << fusionFrameCount_ << " frames)" << std::endl;
                    }
                } else if (event.key.keysym.sym == SDLK_m) {
                    // Extract mesh from TSDF
                    extractMesh();
                } else if (event.key.keysym.sym == SDLK_r) {
                    // Reset TSDF volume and tracking
                    if (tsdfVolume_) {
                        std::lock_guard<std::mutex> lock(tsdfMutex_);
                        tsdfVolume_->reset();
                        renderer->getMeshRenderer().clear();
                        renderer->getCameraVisualizer().clearTrajectory();
                        if (trajectoryVis_) trajectoryVis_->clear();
                        if (orbTracker_) orbTracker_->reset();
                        fusionFrameCount_ = 0;
                        trackingInitialized_ = false;
                        currentCameraPose_ = Mat4::identity();
                        std::cout << "TSDF volume and tracking reset" << std::endl;
                    }
                } else if (event.key.keysym.sym == SDLK_p) {
                    // Toggle point cloud visibility
                    bool enabled = !renderer->isPointCloudEnabled();
                    renderer->setPointCloudEnabled(enabled);
                    std::cout << "Point cloud: " << (enabled ? "ON" : "OFF") << std::endl;
                } else if (event.key.keysym.sym == SDLK_w) {
                    // Toggle wireframe mode
                    bool wireframe = !renderer->getMeshRenderer().isWireframe();
                    renderer->getMeshRenderer().setWireframe(wireframe);
                    std::cout << "Wireframe mode: " << (wireframe ? "ON" : "OFF") << std::endl;
                }
                break;

            case SDL_MOUSEBUTTONDOWN:
                if (event.button.button == SDL_BUTTON_LEFT) {
                    leftMouseDown = true;
                    lastX = event.button.x;
                    lastY = event.button.y;
                } else if (event.button.button == SDL_BUTTON_RIGHT) {
                    rightMouseDown = true;
                    lastX = event.button.x;
                    lastY = event.button.y;
                }
                break;

            case SDL_MOUSEBUTTONUP:
                if (event.button.button == SDL_BUTTON_LEFT) {
                    leftMouseDown = false;
                } else if (event.button.button == SDL_BUTTON_RIGHT) {
                    rightMouseDown = false;
                }
                break;

            case SDL_MOUSEMOTION:
                if (leftMouseDown) {
                    // Left mouse: Rotate
                    int deltaX = event.motion.x - lastX;
                    int deltaY = event.motion.y - lastY;
                    renderer->addRotation(deltaY * 0.5f, deltaX * 0.5f);
                    lastX = event.motion.x;
                    lastY = event.motion.y;
                } else if (rightMouseDown) {
                    // Right mouse: Pan
                    int deltaX = event.motion.x - lastX;
                    int deltaY = event.motion.y - lastY;
                    renderer->addPan(deltaX * 0.002f, -deltaY * 0.002f);
                    lastX = event.motion.x;
                    lastY = event.motion.y;
                }
                break;

            case SDL_MOUSEWHEEL:
                renderer->addZoom(event.wheel.y * 0.1f);
                break;
        }
    }
}

void Application::update() {
    // Update camera visualizer with real intrinsics when available
    static bool intrinsicsUpdated = false;

    if (!intrinsicsUpdated && cameraCapture && cameraCapture->hasIntrinsics()) {
        rs2_intrinsics intrinsics;
        if (cameraCapture->getDepthIntrinsics(intrinsics)) {
            Mat4 pose = Mat4::identity();
            renderer->getCameraVisualizer().updateCamera(pose, intrinsics);
            intrinsicsUpdated = true;
            std::cout << "Camera visualizer updated with real intrinsics" << std::endl;
        }
    }

    // Update trajectory visualizer (OpenCV window)
    if (trajectoryVis_ && fusionEnabled_) {
        trajectoryVis_->update();
    }
}

void Application::render() {
    renderer->render(window->getWidth(), window->getHeight());
    window->swapBuffers();
}

void Application::initCameraVisualizer() {
    // Default intrinsics for D415 at 640x480
    rs2_intrinsics intrinsics;
    intrinsics.width = 640;
    intrinsics.height = 480;
    intrinsics.fx = 597.0f;
    intrinsics.fy = 597.0f;
    intrinsics.ppx = 320.0f;
    intrinsics.ppy = 240.0f;
    intrinsics.model = RS2_DISTORTION_NONE;

    // Camera at origin, looking along +Z axis (identity pose)
    Mat4 pose = Mat4::identity();

    auto& visualizer = renderer->getCameraVisualizer();
    visualizer.updateCamera(pose, intrinsics);

    std::cout << "Camera visualizer initialized at origin" << std::endl;
}

void Application::initTSDFVolume() {
    TSDFVolume::Params params;
    // Volume centered around camera view
    params.sizeX = 1.0f;    // 1 meter wide
    params.sizeY = 1.0f;    // 1 meter tall
    params.sizeZ = 1.0f;    // 1 meter deep
    // Higher resolution for better detail (384³ = ~2.6mm voxel, ~450MB)
    params.resolutionX = 384;
    params.resolutionY = 384;
    params.resolutionZ = 384;
    // Origin offset so volume is in front of camera (0.3m to 1.3m)
    params.origin = Vec3(-0.5f, -0.5f, 0.3f);
    params.truncationDist = 0.015f;  // 1.5cm truncation distance (tighter)
    params.maxWeight = 128.0f;

    tsdfVolume_ = std::make_unique<TSDFVolume>(params);
    std::cout << "TSDF volume initialized" << std::endl;
}

void Application::extractMesh() {
    if (!tsdfVolume_) {
        std::cout << "No TSDF volume available" << std::endl;
        return;
    }

    std::cout << "Extracting mesh from TSDF..." << std::endl;
    auto startTime = std::chrono::high_resolution_clock::now();

    TriangleMesh mesh;
    {
        std::lock_guard<std::mutex> lock(tsdfMutex_);
        mesh = marchingCubes_.extract(*tsdfVolume_);
    }

    auto endTime = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);

    if (mesh.empty()) {
        std::cout << "No surface found in TSDF volume" << std::endl;
        return;
    }

    std::cout << "Mesh extracted: " << mesh.triangleCount() << " triangles in " << duration.count() << " ms" << std::endl;

    // Upload mesh to renderer
    renderer->getMeshRenderer().uploadMesh(mesh);
}

