cmake_minimum_required(VERSION 3.16)
project(agibot_g2_control VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(G2_BUILD_TESTS "Build the GoogleTest unit/integration tests" ON)
option(G2_GDK_STUB "Compile-check the GDK backend against tests/gdk_stub (CI only, never for a robot)" OFF)
set(G2_WITH_ROS2 "AUTO" CACHE STRING "Build the Isaac Sim (ROS 2) backend: AUTO, ON or OFF")
set(G2_WITH_GDK "AUTO" CACHE STRING "Build the real-robot (AgiBot GDK) backend: AUTO, ON or OFF")
set(GDK_HOME "$ENV{HOME}/.cache/agibot" CACHE PATH "GDK installation (contains app/gdk/build_dep)")
if(DEFINED ENV{GDK_HOME})
  set(GDK_HOME "$ENV{GDK_HOME}" CACHE PATH "GDK installation" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(pinocchio REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(yaml-cpp REQUIRED)
if(TARGET yaml-cpp::yaml-cpp)
  set(G2_YAML_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(G2_YAML_TARGET yaml-cpp)
else()
  message(FATAL_ERROR "yaml-cpp target not found")
endif()

set(G2_SHARE_DIR "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}")
set(G2_DEFAULT_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/config/g2_bread_to_toaster.yaml")

# ---------------------------------------------------------------------------- core
add_library(g2_core
  src/core/config.cpp
  src/core/external_torque.cpp
  src/core/geometry.cpp
  src/core/gripper_mapping.cpp
  src/core/ik_solver.cpp
  src/core/logging.cpp
  src/core/robot_model.cpp
  src/core/safety_monitor.cpp
  src/core/self_collision.cpp
  src/core/trajectory.cpp)
target_include_directories(g2_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(g2_core PUBLIC Eigen3::Eigen PRIVATE pinocchio::pinocchio ${G2_YAML_TARGET})

# ---------------------------------------------------------------------------- perception
add_library(g2_perception
  src/perception/bun_detector.cpp
  src/perception/camera.cpp
  src/perception/grasp_planner.cpp
  src/perception/plane_fit.cpp)
target_link_libraries(g2_perception PUBLIC g2_core opencv_core opencv_imgproc)
target_include_directories(g2_perception SYSTEM PUBLIC ${OpenCV_INCLUDE_DIRS})

# ---------------------------------------------------------------------------- robot backends + task
add_library(g2_robot
  src/robot/mock_robot.cpp
  src/robot/robot_interface.cpp
  src/robot/scene.cpp
  src/robot/simulated_controller.cpp)
target_link_libraries(g2_robot PUBLIC g2_perception)

add_library(g2_task
  src/task/bread_to_toaster_task.cpp
  src/task/collision_checker.cpp
  src/task/motion_executor.cpp
  src/task/app_common.cpp)
target_link_libraries(g2_task PUBLIC g2_robot)
target_compile_definitions(g2_task PRIVATE G2_DEFAULT_CONFIG="${G2_DEFAULT_CONFIG}")

add_executable(g2_bread_to_toaster_mock apps/main_mock.cpp)
target_link_libraries(g2_bread_to_toaster_mock PRIVATE g2_task)

set(G2_INSTALL_TARGETS g2_bread_to_toaster_mock)

# ---------------------------------------------------------------------------- Isaac Sim backend (ROS 2)
if(NOT G2_WITH_ROS2 STREQUAL "OFF")
  find_package(rclcpp QUIET)
  find_package(sensor_msgs QUIET)
  if(rclcpp_FOUND AND sensor_msgs_FOUND)
    add_executable(g2_bread_to_toaster_isaac apps/main_isaac.cpp src/robot/isaac_sim_robot.cpp)
    target_link_libraries(g2_bread_to_toaster_isaac PRIVATE g2_task)
    if(TARGET rclcpp::rclcpp)
      target_link_libraries(g2_bread_to_toaster_isaac PRIVATE rclcpp::rclcpp ${sensor_msgs_TARGETS})
    else()
      find_package(ament_cmake REQUIRED)
      ament_target_dependencies(g2_bread_to_toaster_isaac rclcpp sensor_msgs)
    endif()
    list(APPEND G2_INSTALL_TARGETS g2_bread_to_toaster_isaac)
    message(STATUS "Isaac Sim (ROS 2) backend: enabled")
  elseif(G2_WITH_ROS2 STREQUAL "ON")
    message(FATAL_ERROR "G2_WITH_ROS2=ON but rclcpp/sensor_msgs were not found (source /opt/ros/humble/setup.bash)")
  else()
    message(STATUS "Isaac Sim (ROS 2) backend: disabled (rclcpp not found)")
  endif()
endif()

# ---------------------------------------------------------------------------- real robot backend (GDK 4.2.5)
function(g2_add_gdk_executable name gdk_include gdk_library)
  add_executable(${name} apps/main_gdk.cpp src/robot/gdk_robot.cpp)
  target_include_directories(${name} SYSTEM PRIVATE "${gdk_include}")
  target_link_libraries(${name} PRIVATE g2_task ${gdk_library})
  if(TARGET opencv_imgcodecs)
    target_link_libraries(${name} PRIVATE opencv_imgcodecs)
    target_compile_definitions(${name} PRIVATE G2_HAVE_IMGCODECS)
  endif()
endfunction()

if(G2_GDK_STUB)
  add_library(gdk_stub SHARED tests/gdk_stub/gdk_stub.cpp)
  target_include_directories(gdk_stub PUBLIC tests/gdk_stub/include)
  g2_add_gdk_executable(g2_bread_to_toaster_gdk_stubcheck "${CMAKE_CURRENT_SOURCE_DIR}/tests/gdk_stub/include" gdk_stub)
  message(STATUS "GDK backend: compile check against the stub header")
elseif(NOT G2_WITH_GDK STREQUAL "OFF")
  set(GDK_ARCH_DIR "${GDK_HOME}/app/gdk/build_dep/cpp/${CMAKE_SYSTEM_PROCESSOR}")
  find_path(GDK_INCLUDE_DIR NAMES gdk/gdk.h HINTS "${GDK_ARCH_DIR}/include" NO_DEFAULT_PATH)
  find_library(GDK_ADAPTER_LIBRARY NAMES gdk_adapter HINTS "${GDK_ARCH_DIR}/lib" NO_DEFAULT_PATH)
  if(GDK_INCLUDE_DIR AND GDK_ADAPTER_LIBRARY)
    g2_add_gdk_executable(g2_bread_to_toaster_gdk "${GDK_INCLUDE_DIR}" "${GDK_ADAPTER_LIBRARY}")
    list(APPEND G2_INSTALL_TARGETS g2_bread_to_toaster_gdk)
    message(STATUS "GDK backend: enabled (${GDK_ADAPTER_LIBRARY})")
  elseif(G2_WITH_GDK STREQUAL "ON")
    message(FATAL_ERROR "G2_WITH_GDK=ON but the GDK was not found under ${GDK_ARCH_DIR}")
  else()
    message(STATUS "GDK backend: disabled (GDK not found under ${GDK_ARCH_DIR})")
  endif()
endif()

# ---------------------------------------------------------------------------- tests
if(G2_BUILD_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  if(TARGET GTest::gtest_main)
    set(G2_GTEST_TARGETS GTest::gtest_main)
  else()
    set(G2_GTEST_TARGETS GTest::Main GTest::GTest)
  endif()
  set(G2_TESTS
    test_config
    test_geometry
    test_robot_model
    test_ik_solver
    test_trajectory
    test_external_torque
    test_camera
    test_plane_fit
    test_bun_detector
    test_grasp_planner
    test_simulated_controller
    test_self_collision
    test_task_mock)
  foreach(t IN LISTS G2_TESTS)
    add_executable(${t} tests/${t}.cpp tests/test_utils.cpp)
    target_link_libraries(${t} PRIVATE g2_task ${G2_GTEST_TARGETS})
    target_compile_definitions(${t} PRIVATE G2_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME ${t} COMMAND ${t})
  endforeach()
  set_tests_properties(test_task_mock PROPERTIES TIMEOUT 600)
endif()

# ---------------------------------------------------------------------------- install
install(TARGETS ${G2_INSTALL_TARGETS} RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY third_party/g2_description DESTINATION share/${PROJECT_NAME}/third_party)
install(DIRECTORY sim DESTINATION share/${PROJECT_NAME})
