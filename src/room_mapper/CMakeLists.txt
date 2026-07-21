cmake_minimum_required(VERSION 3.8)
project(room_mapper)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

add_executable(cloud_accumulator src/cloud_accumulator.cpp)
target_include_directories(cloud_accumulator PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(cloud_accumulator ${PCL_LIBRARIES})
ament_target_dependencies(cloud_accumulator
  rclcpp
  sensor_msgs
  std_srvs
  pcl_conversions)

install(TARGETS cloud_accumulator
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
