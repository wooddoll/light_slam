cmake_minimum_required(VERSION 3.16)
project(light_slam LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wno-unused-parameter)

# Stage 1 (M0-M5, dev_plan 1.1): OpenCV / Eigen / Ceres are used freely.
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs features2d video calib3d)
find_package(Ceres 2.1 REQUIRED)
message(STATUS "Eigen ${Eigen3_VERSION}, OpenCV ${OpenCV_VERSION}, Ceres ${Ceres_VERSION}")

enable_testing()
add_subdirectory(slam)
add_subdirectory(apps)
add_subdirectory(tests)
