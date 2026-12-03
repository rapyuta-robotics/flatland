cmake_minimum_required(VERSION 3.5)

project(flatland_server)

# Default to C++14
# if(NOT CMAKE_CXX_STANDARD)
#   set(CMAKE_CXX_STANDARD 17)
# endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -std=c++17)
endif()

## Find macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages

find_package(ament_cmake REQUIRED)

find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(flatland_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(flatland_box2d REQUIRED)

# Lua: code uses only standard 5.1..5.4-compatible calls; the system ships the
# 5.4 runtime, so accept any Lua and require it (it's a hard dependency of the
# YAML preprocessor).
find_package(Lua REQUIRED)

# OpenCV
find_package(OpenCV REQUIRED)

# Boost
# Boost 1.90 / CMake 4.x: Boost.System is header-only (no 'system' component) and
# date_time is unused here; only filesystem is a compiled component we need.
find_package(Boost REQUIRED COMPONENTS filesystem)
find_package(Threads)

##############
## coverage ##
##############

#set(COVERAGE "OFF" CACHE STRING "Enable coverage generation.")

#message(STATUS "Using COVERAGE: ${COVERAGE}")
#if("${COVERAGE}" STREQUAL "ON")
#    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage -fprofile-arcs -ftest-coverage")
#endif()


###########
## Build ##
###########

## Flatland server library
add_library(flatland_lib SHARED
  src/simulation_manager.cpp
  src/world.cpp
  src/layer.cpp
  src/model.cpp
  src/entity.cpp
  src/debug_visualization.cpp
  src/geometry.cpp
  src/body.cpp
  src/joint.cpp
  src/model_body.cpp
  src/collision_filter_registry.cpp
  src/model_plugin.cpp
  src/world_plugin.cpp
  src/plugin_manager.cpp
  src/interactive_marker_manager.cpp
  src/timekeeper.cpp
  src/service_manager.cpp
  src/yaml_reader.cpp
  src/dummy_model_plugin.cpp 
  src/dummy_world_plugin.cpp
  src/yaml_preprocessor.cpp
)

target_include_directories(flatland_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${LUA_INCLUDE_DIR})

# ament_target_dependencies() was removed in ROS 2 Lyrical; link the modern
# imported targets (${<pkg>_TARGETS}) instead.
foreach(dep IN ITEMS flatland_box2d rclcpp flatland_msgs yaml_cpp_vendor pluginlib geometry_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs visualization_msgs interactive_markers sensor_msgs)
  target_link_libraries(flatland_lib ${${dep}_TARGETS})
endforeach()

target_link_libraries(flatland_lib
  ${OpenCV_LIBRARIES}
  ${Boost_LIBRARIES}
  ${Boost_FILESYSTEM_LIBRARY}
  ${LUA_LIBRARIES}
  yaml-cpp
)

## Declare a C++ executable
add_executable(flatland_server src/flatland_server_node.cpp)
foreach(dep IN ITEMS flatland_box2d rclcpp flatland_msgs yaml_cpp_vendor pluginlib geometry_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs visualization_msgs interactive_markers)
  target_link_libraries(flatland_server ${${dep}_TARGETS})
endforeach()

target_include_directories(flatland_server
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${LUA_INCLUDE_DIR}
    ${yaml_cpp_vendor_INCLUDE_DIRS})

## Specify libraries to link a library or executable target against
target_link_libraries(flatland_server
  ${OpenCV_LIBRARIES}
  ${Boost_LIBRARIES}
  ${Boost_FILESYSTEM_LIBRARY}
  ${LUA_LIBRARIES}
  yaml-cpp
  flatland_lib
)


ament_export_targets(export_flatland_lib HAS_LIBRARY_TARGET)
ament_export_libraries(flatland_lib)
ament_export_dependencies(rclcpp flatland_box2d flatland_msgs yaml_cpp_vendor pluginlib geometry_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs)
ament_export_include_directories(include)


#############
## Testing ##
#############

if(BUILD_TESTING)

  # Include linting tests
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(${PROJECT_NAME}_null_test test/null.cpp)
  
  ament_add_gtest(message_server_test test/message_server_test.cpp)
  target_link_libraries(message_server_test flatland_lib)

  find_package(ament_cmake_ros REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_ros_isolated_gtest(world_access_test test/world_access_test.cpp)
  target_link_libraries(world_access_test flatland_lib)

  ament_add_ros_isolated_gtest(world_plugins_file_test test/world_plugins_file_test.cpp TIMEOUT 60)
  target_link_libraries(world_plugins_file_test flatland_lib ${rosgraph_msgs_TARGETS})

  ament_add_ros_isolated_gtest(dynamic_fast_sim_test test/dynamic_fast_sim_test.cpp)
  target_link_libraries(dynamic_fast_sim_test flatland_lib)

  ament_add_ros_isolated_gtest(world_reload_test test/world_reload_test.cpp TIMEOUT 60)
  target_link_libraries(world_reload_test flatland_lib)

  ament_add_ros_isolated_gtest(simulation_manager_test test/simulation_manager_test.cpp TIMEOUT 60)
  target_link_libraries(simulation_manager_test flatland_lib ${rosgraph_msgs_TARGETS})

  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(launch_file server.launch server.launch.py)
    string(REPLACE "." "_" test_name ${launch_file})
    add_launch_test(test/server_launch_test.py
      TARGET ${test_name}_test
      ARGS "launch_file:=${launch_file}"
      TIMEOUT 90
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
  endforeach()

  ament_add_gtest(load_world_test test/load_world_test.cpp)
  target_link_libraries(load_world_test flatland_lib)

  ament_add_gtest(model_test test/model_test.cpp)
  target_link_libraries(model_test flatland_lib)

  ament_add_gtest(geometry_test test/geometry_test.cpp)
  target_link_libraries(geometry_test flatland_lib)

  ament_add_gtest(collision_filter_registry_test test/collision_filter_registry_test.cpp)
  target_link_libraries(collision_filter_registry_test flatland_lib)

  ament_add_gtest(plugin_manager_test test/plugin_manager_test.cpp)
  target_link_libraries(plugin_manager_test flatland_lib)

  ament_add_gtest(yaml_preprocessor_test test/yaml_preprocessor/yaml_preprocessor_test.cpp)
  target_link_libraries(yaml_preprocessor_test flatland_lib yaml-cpp)

  ament_add_gtest(dummy_world_plugin_test test/dummy_world_plugin_test.cpp)
  target_link_libraries(dummy_world_plugin_test flatland_lib yaml-cpp)

  ament_add_gtest(dummy_model_plugin_test test/dummy_model_plugin_test.cpp)
  target_link_libraries(dummy_model_plugin_test flatland_lib)

  ament_add_gtest(service_manager_test test/service_manager_test.cpp)
  target_link_libraries(service_manager_test flatland_lib)

  ament_add_gtest(debug_visualization_test test/debug_visualization_test.cpp)
  target_link_libraries(debug_visualization_test flatland_lib)
endif()

#############
## Install ##
#############

pluginlib_export_plugin_description_file(flatland_server plugin_description.xml)

install(
  TARGETS flatland_lib
  EXPORT export_flatland_lib
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Mark executables and/or libraries for installation
install(TARGETS flatland_server
  DESTINATION lib/${PROJECT_NAME}
)

# Mark cpp header files for installation
install(
  DIRECTORY include/
  DESTINATION include
)

# Install launchfiles
install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}/
)

install(DIRECTORY test/conestogo_office_test
    DESTINATION share/${PROJECT_NAME}/test
)

ament_package()
