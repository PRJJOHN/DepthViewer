#pragma once

#include "SDLWindow.hpp"
#include "Renderer.hpp"
#include "CameraCapture.hpp"
#include <memory>
#include <atomic>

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

    std::atomic<bool> isRunning{true};

    void handleEvents();
    void update();
    void render();
    void initCameraVisualizer();
};
