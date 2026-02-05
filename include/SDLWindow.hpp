#pragma once

#include <SDL.h>
#include <string>

class SDLWindow {
public:
    SDLWindow();
    ~SDLWindow();

    bool init(const std::string& title, int width, int height);
    void cleanup();

    SDL_Window* getSDLWindow() const { return window; }
    SDL_GLContext getGLContext() const { return glContext; }

    int getWidth() const { return width; }
    int getHeight() const { return height; }

    void swapBuffers();

private:
    SDL_Window* window = nullptr;
    SDL_GLContext glContext = nullptr;

    int width = 0;
    int height = 0;
};
