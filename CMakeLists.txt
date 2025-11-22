cmake_minimum_required(VERSION 3.15)
project(DroneSimulation)
set (CMAKE_CXX_STANDARD 14)


set(CMAKE_BUILD_TYPE "Release" CACHE STRING "" FORCE)

# Set output directories for libraries and executables
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY $<1:${CMAKE_BINARY_DIR}/output/bin>)

# Add the rendering framework 3D project directory
add_subdirectory(lib/RenderingFramework3D)

# Include project headers
include_directories(dronsim2d sim2D/source)
include_directories(dronsim2d sim2D/source/core)
include_directories(dronsim2d sim2D/source/physics)
include_directories(dronsim2d sim2D/source/control)
include_directories(dronsim2d sim2D/source/control/actuators)
include_directories(dronsim2d sim2D/source/control/controllers)
include_directories(dronsim2d sim2D/source/control/sensors)


include_directories(lib/RenderingFramework3D/include)
link_directories(lib/RenderingFramework3D/lib/glfw/x86_64)
link_directories(${VULKAN_DIR}/Lib)
link_directories(${VULKAN_DIR}/x86_64/lib)

# Source files
file(GLOB_RECURSE SIM2D_SRC_FILES
    sim2D/source/*.cpp
)

#build dronesim2d test scene
add_executable(dronesim2d ${SIM2D_SRC_FILES})

#link test scene with rendering framework library
target_link_libraries(dronesim2d rfw3d)