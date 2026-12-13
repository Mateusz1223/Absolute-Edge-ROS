cmake_minimum_required(VERSION 3.8)
project(cpp_hydrolab_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(gz-transport13 REQUIRED)

find_package(OpenCV REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

include_directories(include)

add_library(libhelpers
  src/libhelpers/helpers.cpp
  src/libhelpers/window_manager.cpp
)
target_link_libraries(libhelpers PUBLIC
  ${OpenCV_LIBS}
)

add_executable(ball_detector src/ball_detector_node.cpp)
ament_target_dependencies(ball_detector
  rclcpp
  std_msgs
)
target_link_libraries(ball_detector
  libhelpers
  gz-transport13::gz-transport13
  opencv_core
  opencv_imgproc
  opencv_highgui
)

install(TARGETS
  ball_detector
  DESTINATION lib/${PROJECT_NAME})

ament_package()
