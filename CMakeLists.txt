cmake_minimum_required(VERSION 3.16)
project(robot_resource_governor VERSION 0.1.0)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(RRG_BUILD_ROS "Build ROS 2 diagnostic wrapper node" ON)

find_package(Threads REQUIRED)

if(RRG_BUILD_ROS)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
else()
  include(CTest)
endif()

set(RRG_WARN_FLAGS -Wall -Wextra -Wpedantic)

# ============================================================================
# 核心库（零 ROS 依赖，纯 C++20，可独立拆仓与交叉编译）
# ============================================================================
add_library(robot_resource_governor_core STATIC
  src/cpu_topology.cpp
  src/proc_monitor.cpp
  src/cgroup_controller.cpp
  src/policy_engine.cpp
  src/governor.cpp
)
target_include_directories(robot_resource_governor_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_resource_governor_core PUBLIC Threads::Threads)
set_property(TARGET robot_resource_governor_core PROPERTY POSITION_INDEPENDENT_CODE ON)
target_compile_options(robot_resource_governor_core PRIVATE ${RRG_WARN_FLAGS})

# 独立零 ROS 守护进程 CLI
add_executable(robot_resource_governor_daemon src/governor_daemon.cpp)
target_link_libraries(robot_resource_governor_daemon PRIVATE robot_resource_governor_core)
target_compile_options(robot_resource_governor_daemon PRIVATE ${RRG_WARN_FLAGS})

if(RRG_BUILD_ROS)
  add_executable(robot_resource_governor_node src/governor_node.cpp)
  ament_target_dependencies(robot_resource_governor_node PUBLIC rclcpp diagnostic_msgs)
  target_link_libraries(robot_resource_governor_node PRIVATE robot_resource_governor_core)
  target_compile_options(robot_resource_governor_node PRIVATE ${RRG_WARN_FLAGS})

  install(TARGETS robot_resource_governor_core
    EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
  )
  install(TARGETS robot_resource_governor_daemon robot_resource_governor_node
    DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
  install(DIRECTORY config systemd DESTINATION share/${PROJECT_NAME})
else()
  include(CMakePackageConfigHelpers)
  install(TARGETS robot_resource_governor_core
    EXPORT robot_resource_governorTargets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
  )
  install(TARGETS robot_resource_governor_daemon RUNTIME DESTINATION bin)
  install(EXPORT robot_resource_governorTargets
    FILE robot_resource_governorTargets.cmake
    NAMESPACE robot_resource_governor::
    DESTINATION lib/cmake/${PROJECT_NAME}
  )
  configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/robot_resource_governorConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/robot_resource_governorConfig.cmake
    INSTALL_DESTINATION lib/cmake/${PROJECT_NAME}
  )
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/robot_resource_governorConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
  )
  install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/robot_resource_governorConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/robot_resource_governorConfigVersion.cmake
    DESTINATION lib/cmake/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
endif()

function(rrg_add_gtest target_name src_file)
  if(RRG_BUILD_ROS)
    ament_add_gtest(${target_name} ${src_file})
    if(TARGET ${target_name})
      target_link_libraries(${target_name} robot_resource_governor_core)
      target_compile_options(${target_name} PRIVATE ${RRG_WARN_FLAGS})
    endif()
  else()
    add_executable(${target_name} ${src_file})
    target_link_libraries(${target_name} PRIVATE
      robot_resource_governor_core GTest::gtest GTest::gtest_main)
    target_compile_options(${target_name} PRIVATE ${RRG_WARN_FLAGS})
    add_test(NAME ${target_name} COMMAND ${target_name} --gtest_brief=1)
  endif()
endfunction()

if(BUILD_TESTING)
  if(RRG_BUILD_ROS)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
    find_package(ament_cmake_gtest REQUIRED)
  else()
    find_package(GTest REQUIRED)
  endif()

  rrg_add_gtest(test_cpu_topology test/test_cpu_topology.cpp)
  rrg_add_gtest(test_policy_engine test/test_policy_engine.cpp)
  rrg_add_gtest(test_cgroup_and_governor test/test_cgroup_and_governor.cpp)
endif()

if(RRG_BUILD_ROS)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_package()
endif()
