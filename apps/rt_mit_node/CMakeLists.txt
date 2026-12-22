cmake_minimum_required(VERSION 3.16)
project(piper_rt_mit_node LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(agx_arm_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)

get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)

add_executable(rt_mit_controller
  src/rt_mit_controller.cpp
  "${REPO_ROOT}/core/src/control/joint_impedance.cpp"
)

target_include_directories(rt_mit_controller PRIVATE
  "${REPO_ROOT}/core/include"
  ${EIGEN3_INCLUDE_DIR}
)

target_compile_options(rt_mit_controller PRIVATE -O3 -Wall -Wextra)

target_link_libraries(rt_mit_controller
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${agx_arm_msgs_TARGETS}
  Threads::Threads
)
