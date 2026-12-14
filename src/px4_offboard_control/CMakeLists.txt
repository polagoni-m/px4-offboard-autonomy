cmake_minimum_required(VERSION 3.16)
project(px4_offboard_control LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# gcov instrumentation for the structural-coverage report (scripts/coverage.sh).
option(PX4_OFFBOARD_COVERAGE "Build with gcov line/branch coverage instrumentation" OFF)
if(PX4_OFFBOARD_COVERAGE)
  add_compile_options(--coverage -O0 -g)
  add_link_options(--coverage)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_offboard_interfaces REQUIRED)

# ---------------------------------------------------------------------------
# Core library: trajectory generation, MPC, state machine, geofence.
# No ROS dependency, so it is unit tested without a running graph.
# ---------------------------------------------------------------------------
add_library(px4_offboard_core SHARED
  src/trajectory.cpp
  src/mpc.cpp
  src/mission_state_machine.cpp
  src/geofence.cpp
)
target_include_directories(px4_offboard_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(px4_offboard_core PUBLIC Eigen3::Eigen PRIVATE osqp::osqp)

# ---------------------------------------------------------------------------
# ROS 2 node: lifecycle node, also registered as a composable component.
# ---------------------------------------------------------------------------
add_library(offboard_controller_component SHARED src/offboard_controller_node.cpp)
target_link_libraries(offboard_controller_component PUBLIC
  px4_offboard_core
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  rclcpp_components::component
  ${lifecycle_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${px4_msgs_TARGETS}
  ${px4_offboard_interfaces_TARGETS}
)
rclcpp_components_register_node(offboard_controller_component
  PLUGIN "px4_offboard_control::OffboardControllerNode"
  EXECUTABLE offboard_controller_component_node
)

add_executable(offboard_controller src/offboard_controller_main.cpp)
target_link_libraries(offboard_controller offboard_controller_component)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS px4_offboard_core offboard_controller_component
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS offboard_controller DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(t trajectory mpc state_machine geofence frames test_inputs)
    ament_add_gtest(test_${t} test/test_${t}.cpp)
    target_link_libraries(test_${t} px4_offboard_core)
  endforeach()

  # Node-level test: lifecycle configure() with valid and invalid parameters.
  ament_add_gtest(test_node_configure test/test_node_configure.cpp)
  target_link_libraries(test_node_configure offboard_controller_component)

  # Lint subset: ROS 2 code style (uncrustify) and package.xml schema.
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  ament_uncrustify(LANGUAGE C++)
  ament_xmllint()
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 rclcpp rclcpp_lifecycle px4_msgs px4_offboard_interfaces)
ament_package()
