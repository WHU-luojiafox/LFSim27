cmake_minimum_required(VERSION 3.22)
project(gz_base)

# Apply a local policy floor to legacy third-party CMake files (JsonCpp/GTest).
# The project's own minimum remains 3.22; no command-line workaround is needed.
if(CMAKE_VERSION VERSION_GREATER_EQUAL "4.0")
  if(NOT DEFINED CMAKE_POLICY_VERSION_MINIMUM OR
      CMAKE_POLICY_VERSION_MINIMUM VERSION_LESS "3.10")
    set(CMAKE_POLICY_VERSION_MINIMUM "3.10")
  endif()
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
# ros package
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(tf2_ros REQUIRED)

# ignition package
# Fortress
find_package(ignition-transport11 REQUIRED)
set(IGN_TRANSPORT_VER ${ignition-transport11_VERSION_MAJOR})

find_package(ignition-msgs8 REQUIRED)
set(IGN_MSGS_VER ${ignition-msgs8_VERSION_MAJOR})

message(STATUS "Compiling against Ignition Fortress")


# include
include_directories(include)

# generate gz_base lib
add_library(${PROJECT_NAME} SHARED
  src/gz_module/gz_chassis_actuator.cpp
  src/gz_module/gz_gimbal_actuator.cpp
  src/gz_module/gz_shoot_actuator.cpp
  src/gz_module/gz_gimbal_imu.cpp
  src/gz_module/gz_gimbal_encoder.cpp
  src/gz_module/gz_odometry.cpp
  src/gz_module/gz_light_bar_cmd.cpp
  src/pid.cpp
  src/chassis_controller.cpp
  src/command_mux.cpp
  src/gimbal_controller.cpp
  src/shooter_controller.cpp
  src/odometry_publisher.cpp
  src/sentry_robot_base_node.cpp
  src/terrain_controller.cpp
  src/imported_pose_controller.cpp
  src/gz_module/gz_joint_actuator.cpp
)

set(dependencies
  rclcpp
  rclcpp_components
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  interfaces
  tf2_ros
)

ament_target_dependencies(${PROJECT_NAME} ${dependencies})

target_link_libraries(${PROJECT_NAME}
    ignition-msgs${IGN_MSGS_VER}::core
    ignition-transport${IGN_TRANSPORT_VER}::core
)

# nodes
add_executable(sentry_robot_base src/sentry_robot_base_main.cpp)
target_link_libraries(sentry_robot_base ${PROJECT_NAME})

# register component nodes
rclcpp_components_register_nodes(${PROJECT_NAME} "gz_base::SentryRobotBaseNode")

# Install include directories
install(DIRECTORY include/
  DESTINATION include
)

# Install libraries
install(TARGETS ${PROJECT_NAME}
    EXPORT ${PROJECT_NAME}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
    INCLUDES DESTINATION include
)

# Install executables
install(TARGETS
      sentry_robot_base
  DESTINATION lib/${PROJECT_NAME}
)

# Install executable scripts
install(PROGRAMS
        scripts/teleop_imported.py
        scripts/test_chassis_cmd.py
        scripts/test_gimbal_cmd.py
        scripts/test_gimbal_cmd2.py
        scripts/test_shoot_cmd.py
    DESTINATION lib/${PROJECT_NAME})

# test
if(BUILD_TESTING)
  enable_testing()
  add_executable(test_stopped_pose_window test/test_stopped_pose_window.cpp)
  target_include_directories(test_stopped_pose_window PRIVATE include)
  add_test(NAME stopped_pose_window COMMAND test_stopped_pose_window)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies})
ament_export_dependencies(ignition-msgs${IGN_MSGS_VER})
ament_export_dependencies(ignition-transport${IGN_TRANSPORT_VER})
ament_package()
