cmake_minimum_required(VERSION 3.8)
project(humanoid_kinematic_odometry)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(dynamixel_hardware_msgs REQUIRED)
find_package(humanoid_interfaces REQUIRED)

find_package(ament_index_cpp REQUIRED)
find_package(pinocchio REQUIRED)

add_executable(kinematic_odometry
  src/setup.cpp
  src/kinematics.cpp
  src/odometry.cpp
)

target_include_directories(kinematic_odometry PRIVATE include)
target_compile_features(kinematic_odometry PRIVATE cxx_std_17)
ament_target_dependencies(kinematic_odometry
  rclcpp
  dynamixel_hardware_msgs
  humanoid_interfaces
  ament_index_cpp
)

target_link_libraries(kinematic_odometry pinocchio::pinocchio)

install(TARGETS kinematic_odometry
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
