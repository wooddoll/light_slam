add_library(light_slam
  camera.cpp
  config.cpp
  dataset.cpp
  imu.cpp
  vi_init.cpp
  orb_features.cpp
  map.cpp
  matcher.cpp
  mih.cpp
  pnp4dof.cpp
  pose_graph.cpp
  optimizer.cpp
  kernel/ba_kernel.cpp
  kernel/klt_kernel.cpp
  kernel/svo_align.cpp
  kernel/feat_kernel.cpp
  kernel/pnp_kernel.cpp
  kernel/kernel_common.cpp
  output.cpp
  system.cpp
)
target_include_directories(light_slam PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(light_slam PUBLIC Eigen3::Eigen ${OpenCV_LIBS} Ceres::ceres)
