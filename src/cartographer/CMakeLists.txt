cmake_minimum_required(VERSION 3.16)
project(tb3_cartographer)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(absl REQUIRED)

add_library(absl_deadlock_off SHARED src/absl_deadlock_off.cpp)
target_link_libraries(absl_deadlock_off PRIVATE absl::synchronization)

install(TARGETS absl_deadlock_off
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
