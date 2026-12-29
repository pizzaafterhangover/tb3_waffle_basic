cmake_minimum_required(VERSION 3.16)
project(bringup)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(dynamixel_sdk REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(drive node/drive.cpp)
target_include_directories(drive PRIVATE include)
target_link_libraries(drive PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  dynamixel_sdk::dynamixel_sdk
  tf2_ros::tf2_ros
)

add_executable(teleop node/teleop.cpp)
target_link_libraries(teleop PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
)

install(TARGETS drive teleop
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_odometry test/test_odometry.cpp)
  target_include_directories(test_odometry PRIVATE include)
endif()

ament_package()
