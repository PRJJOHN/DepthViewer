cmake_minimum_required(VERSION 3.15)

project(RealSensePointCloudViewer)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# OpenCV
set(OpenCV_DIR "D:/lips_metric_project/flutter_vision_win_deps/opencv")
find_package(OpenCV REQUIRED)

# RealSense (manual setup since no cmake config available)
set(REALSENSE2_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/Driver/realsense2/include")
set(REALSENSE2_LIBRARY "${CMAKE_SOURCE_DIR}/Driver/realsense2/lib/x64/realsense2.lib")

# OpenGL
find_package(OpenGL REQUIRED)

# OpenMP for parallel TSDF integration
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
    message(STATUS "OpenMP found")
endif()

# GLAD (OpenGL loader)
set(GLAD_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/src/glad/include")
set(GLAD_SRC "${CMAKE_SOURCE_DIR}/src/glad/src/glad.c")

# SDL2
if (WIN32)
    set(SDL2_DIR "${CMAKE_SOURCE_DIR}/libs/SDL2")
    set(SDL2_INCLUDE_DIR "${SDL2_DIR}/include")
    set(SDL2_LIB_DIR "${SDL2_DIR}/lib/x64")
    set(SDL2_LIBS SDL2 SDL2main)
    link_directories(${SDL2_LIB_DIR})
endif()

include_directories(
    ${OpenCV_INCLUDE_DIRS}
    ${REALSENSE2_INCLUDE_DIR}
    ${OPENGL_INCLUDE_DIRS}
    ${GLAD_INCLUDE_DIR}
    ${SDL2_INCLUDE_DIR}
    ${CMAKE_SOURCE_DIR}/include
)

# Source files
file(GLOB_RECURSE SRC_FILES CONFIGURE_DEPENDS src/*.cpp)
file(GLOB_RECURSE HEADER_FILES CONFIGURE_DEPENDS include/*.hpp include/*.h)

add_executable(${PROJECT_NAME}
    ${SRC_FILES}
    ${HEADER_FILES}
    ${GLAD_SRC}
)

target_link_libraries(${PROJECT_NAME}
    ${OpenCV_LIBS}
    ${REALSENSE2_LIBRARY}
    ${OPENGL_LIBRARIES}
    ${SDL2_LIBS}
    opengl32
)

# Link OpenMP if available
if(OpenMP_CXX_FOUND)
    target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX)
endif()

# Copy DLLs to output directory (Windows)
if(WIN32)
    # Copy RealSense DLLs
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_SOURCE_DIR}/Driver/realsense2/bin/x64/realsense2.dll"
        $<TARGET_FILE_DIR:${PROJECT_NAME}>
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_SOURCE_DIR}/Driver/realsense2/bin/x64/realsense2-ae.dll"
        $<TARGET_FILE_DIR:${PROJECT_NAME}>
    )

    # Copy OpenCV DLLs
    set(OPENCV_BIN_DIR "D:/lips_metric_project/flutter_vision_win_deps/opencv/x64/vc16/bin")
    set(OPENCV_DLLS
        opencv_core460.dll
        opencv_highgui460.dll
        opencv_imgproc460.dll
        opencv_imgcodecs460.dll
        opencv_videoio460.dll
        opencv_videoio_ffmpeg460_64.dll
        opencv_video460.dll
        opencv_dnn460.dll
        opencv_calib3d460.dll
        opencv_features2d460.dll
        opencv_flann460.dll
    )

    foreach(DLL ${OPENCV_DLLS})
        add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${OPENCV_BIN_DIR}/${DLL}"
            $<TARGET_FILE_DIR:${PROJECT_NAME}>
        )
    endforeach()

    # Copy SDL2 DLL
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${SDL2_LIB_DIR}/SDL2.dll"
        $<TARGET_FILE_DIR:${PROJECT_NAME}>
    )

    # Copy shader files to output directory
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${CMAKE_SOURCE_DIR}/shaders"
        $<TARGET_FILE_DIR:${PROJECT_NAME}>/shaders
    )
endif()
