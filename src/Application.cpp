#include "Application.hpp"
#include "Math.hpp"
#include <iostream>
#include <cmath>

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

