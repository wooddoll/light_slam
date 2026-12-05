add_executable(test_m0 test_m0.cpp)
target_link_libraries(test_m0 PRIVATE light_slam)
add_test(NAME test_m0 COMMAND test_m0)
