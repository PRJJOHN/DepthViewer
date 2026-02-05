#include "Application.hpp"
#include <iostream>

#undef main  // SDL defines its own main

int main(int argc, char* argv[]) try {
    std::cout << "RealSense Point Cloud Viewer - OpenGL 4.6" << std::endl;
    std::cout << "==========================================" << std::endl;

    Application app;

    if (!app.init()) {
        std::cerr << "Failed to initialize application" << std::endl;
        return -1;
    }

    app.run();
    app.cleanup();

    return 0;
} catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << std::endl;
    return -1;
} catch (...) {
    std::cerr << "Unknown error occurred" << std::endl;
    return -1;
}
