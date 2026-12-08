add_executable(run_seq run_seq.cpp)
target_link_libraries(run_seq PRIVATE light_slam)
add_executable(vi_init_eval vi_init_eval.cpp)
target_link_libraries(vi_init_eval PRIVATE light_slam)
