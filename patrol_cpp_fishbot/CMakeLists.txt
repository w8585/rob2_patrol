cmake_minimum_required(VERSION 3.5)
project(patrol_cpp_fishbot)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(speak_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(CURL REQUIRED)

set(CURL_LIBRARIES "/usr/lib/x86_64-linux-gnu/libcurl.so.4")
set(CURL_INCLUDE_DIRS "/usr/include/x86_64-linux-gnu")

add_executable(patrol_cpp_fishbot src/patrol_cpp_fishbot.cpp)
ament_target_dependencies(patrol_cpp_fishbot speak_interfaces rclcpp tf2_ros 
              tf2 geometry_msgs rclcpp_action nav2_msgs sensor_msgs cv_bridge OpenCV CURL)

add_executable(speak_server src/speak_server.cpp)
ament_target_dependencies(speak_server rclcpp speak_interfaces)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS patrol_cpp_fishbot speak_server
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)


ament_package()
