#pragma once

#include "SDLWindow.hpp"
#include "Renderer.hpp"
#include "CameraCapture.hpp"
#include "TSDFVolume.hpp"
#include "MarchingCubes.hpp"
#include "ICPTracker.hpp"
#include "ORBTracker.hpp"
#include "TrajectoryVisualizer.hpp"
#include <memory>
#include <atomic>
#include <mutex>

class Application {
public:
    Application();
    ~Application();

    bool init();
    void run();
    void cleanup();

private:
    std::unique_ptr<SDLWindow> window;
    std::unique_ptr<Renderer> renderer;
    std::unique_ptr<CameraCapture> cameraCapture;

    // TSDF reconstruction
    std::unique_ptr<TSDFVolume> tsdfVolume_;
    MarchingCubes marchingCubes_;
    std::atomic<bool> fusionEnabled_{false};
    std::mutex tsdfMutex_;
    int fusionFrameCount_ = 0;

    // Tracking (RGB + Depth with ICP refinement)
    std::unique_ptr<ICPTracker> icpTracker_;
    std::unique_ptr<ORBTracker> orbTracker_;
    Mat4 currentCameraPose_;
    bool trackingInitialized_ = false;

    // Trajectory visualization
    std::unique_ptr<TrajectoryVisualizer> trajectoryVis_;

    std::atomic<bool> isRunning{true};

    void handleEvents();
    void update();
    void render();
    void initCameraVisualizer();
    void initTSDFVolume();
    void extractMesh();
};
