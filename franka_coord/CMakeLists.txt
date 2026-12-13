cmake_minimum_required(VERSION 3.16)
project(franka_coord LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Werror=return-type)
endif()

# Real-robot (libfranka) nodes: src/*_rm*.cpp, src/read_state_r1.cpp, src/motion_generation_franka.cpp
option(FRANKA_COORD_BUILD_REAL_ROBOT "Build the libfranka real-robot nodes" OFF)
if(FRANKA_COORD_BUILD_REAL_ROBOT)
  message(FATAL_ERROR
    "FRANKA_COORD_BUILD_REAL_ROBOT=ON is not supported yet: the real-robot sources "
    "(src/*_rm*.cpp, src/read_state_r1.cpp, src/motion_generation_franka.cpp) are still ROS 1 code. "
    "Reconfigure with -DFRANKA_COORD_BUILD_REAL_ROBOT=OFF.")
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(franka_coord_interfaces REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# ---- internal static libraries ----
# Trajectory math only (no ROS, no libfranka).
# FRANKA_COORD_WITH_LIBFRANKA changes MotionGeneration's layout; it may ONLY be set here, PUBLIC,
# so every translation unit sees the same class (ODR). When the real-robot path is ported:
#   target_sources(motion_generation PRIVATE src/motion_generation_franka.cpp)
#   target_compile_definitions(motion_generation PUBLIC FRANKA_COORD_WITH_LIBFRANKA)
add_library(motion_generation STATIC src/motion_generation.cpp)
target_include_directories(motion_generation PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(motion_generation PUBLIC Eigen3::Eigen)

# Arm geometry (segment distance, FK helper), exact mesh collision checking, pairwise analysis.
add_library(coord_geometry STATIC src/coord_geometry.cpp src/pair_core.cpp src/mesh_collision.cpp)
target_include_directories(coord_geometry PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(coord_geometry PUBLIC
  motion_generation
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  moveit_core::moveit_collision_detection
  moveit_core::moveit_collision_detection_fcl
  geometric_shapes::geometric_shapes
  Eigen3::Eigen)

# ---- executables ----
function(franka_coord_add_node name)
  cmake_parse_arguments(ARG "" "" "LIBS" ${ARGN})
  add_executable(${name} src/${name}.cpp)
  target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(${name} PRIVATE rclcpp::rclcpp ${franka_coord_interfaces_TARGETS} ${ARG_LIBS})
  install(TARGETS ${name} RUNTIME DESTINATION lib/${PROJECT_NAME})
endfunction()

set(FRANKA_COORD_MOVEIT_LIBS
  coord_geometry
  moveit_core::moveit_robot_model
  moveit_core::moveit_robot_state
  moveit_ros_planning::moveit_robot_model_loader)

franka_coord_add_node(read_state_simu   LIBS ${sensor_msgs_TARGETS})
franka_coord_add_node(control_offline   LIBS motion_generation ${sensor_msgs_TARGETS} ${builtin_interfaces_TARGETS})
franka_coord_add_node(control_online    LIBS motion_generation ${sensor_msgs_TARGETS} ${builtin_interfaces_TARGETS})
franka_coord_add_node(coord_offline_all LIBS Eigen3::Eigen ${builtin_interfaces_TARGETS})
franka_coord_add_node(coord_online_all  LIBS Eigen3::Eigen ${builtin_interfaces_TARGETS})
franka_coord_add_node(give_goal_nr)
franka_coord_add_node(goal_sequencer LIBS ${sensor_msgs_TARGETS})
franka_coord_add_node(coord_offline_two_simu LIBS ${FRANKA_COORD_MOVEIT_LIBS} ${sensor_msgs_TARGETS})
franka_coord_add_node(coord_online_two_simu  LIBS ${FRANKA_COORD_MOVEIT_LIBS} ${sensor_msgs_TARGETS})
franka_coord_add_node(sim_visualizer
  LIBS ${FRANKA_COORD_MOVEIT_LIBS}
       ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS}
       ${visualization_msgs_TARGETS} tf2_ros::tf2_ros)

# ---- launch ----
ament_python_install_package(franka_coord_launch)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch PATTERN "ros1" EXCLUDE)

# ---- tests (no ament_lint_auto: legacy code) ----
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_generation test/test_motion_generation.cpp)
  target_link_libraries(test_motion_generation motion_generation)
  ament_add_gtest(test_coord_geometry test/test_coord_geometry.cpp)
  target_link_libraries(test_coord_geometry coord_geometry)

  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(m offline online)
    add_launch_test(test/test_sim.launch.py
      TARGET test_sim_${m}
      ARGS "mode:=${m}"
      TIMEOUT 240
      ENV ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  endforeach()
endif()

ament_package()
