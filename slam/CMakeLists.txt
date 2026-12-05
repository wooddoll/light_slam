add_library(light_slam
  config.cpp
  dataset.cpp
  output.cpp
)
target_include_directories(light_slam PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(light_slam PUBLIC Eigen3::Eigen ${OpenCV_LIBS} Ceres::ceres)
