cmake_minimum_required(VERSION 3.16)
project(rc_car_harness LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(RC_CONTROL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../firmware/lib/rc_control")

add_library(rc_control STATIC
  "${RC_CONTROL_DIR}/src/geometry.cpp"
  "${RC_CONTROL_DIR}/src/differential.cpp"
  "${RC_CONTROL_DIR}/src/motor_conditioning.cpp"
  "${RC_CONTROL_DIR}/src/steering.cpp"
  "${RC_CONTROL_DIR}/src/safety.cpp"
  "${RC_CONTROL_DIR}/src/protocol.cpp"
  "${RC_CONTROL_DIR}/src/controller_input.cpp"
  "${RC_CONTROL_DIR}/src/hid_gamepad.cpp"
)

target_include_directories(rc_control PUBLIC "${RC_CONTROL_DIR}/include")
target_compile_options(rc_control PRIVATE -Wall -Wextra -Wpedantic -Werror)

enable_testing()

add_executable(test_rc_control tests/test_rc_control.cpp)
target_link_libraries(test_rc_control PRIVATE rc_control)
target_compile_options(test_rc_control PRIVATE -Wall -Wextra -Wpedantic -Werror)
add_test(NAME rc_control_unit_tests COMMAND test_rc_control)

add_executable(rc_diff_sim tools/diff_sim.cpp)
target_link_libraries(rc_diff_sim PRIVATE rc_control)
target_compile_options(rc_diff_sim PRIVATE -Wall -Wextra -Wpedantic)
