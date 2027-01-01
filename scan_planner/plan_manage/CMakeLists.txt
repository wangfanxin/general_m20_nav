cmake_minimum_required(VERSION 3.8)
project(scan_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

# ------------------------------------------------------------------------------
# 查找 ROS 2 与第三方库依赖 / Find ROS 2 and system dependencies
# ------------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(path_searching REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(pcl_conversions REQUIRED)
find_package(plan_env REQUIRED)
find_package(rclcpp REQUIRED)
find_package(scan_planner_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(traj_utils REQUIRED)
find_package(visualization_msgs REQUIRED)

# ------------------------------------------------------------------------------
# 核心规划器节点 (原版算法保持完全不变) / Core planner node (untouched)
# ------------------------------------------------------------------------------
set(scan_planner_dependencies
  ament_index_cpp bspline_opt geometry_msgs nav_msgs path_searching plan_env
  rclcpp scan_planner_msgs sensor_msgs std_msgs tf2 tf2_geometry_msgs tf2_ros
  traj_utils visualization_msgs)

add_executable(scan_planner_node
  src/scan_planner_node.cpp
  src/scan_replan_fsm.cpp
  src/planner_manager.cpp)
target_include_directories(scan_planner_node PRIVATE include)
ament_target_dependencies(scan_planner_node ${scan_planner_dependencies})
target_link_libraries(scan_planner_node Eigen3::Eigen)

# The ROS runtime is assembled here from the same sources used on the desktop.
get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(M20 "${ROOT}/m20")
set(UI "${ROOT}/UI")
set(PCT "${ROOT}/pct")
add_executable(closed_loop_controller src/closed_loop_controller.cpp)
target_include_directories(closed_loop_controller PRIVATE include)
ament_target_dependencies(closed_loop_controller
  bspline_opt geometry_msgs nav_msgs rclcpp scan_planner_msgs sensor_msgs
  std_msgs tf2 tf2_geometry_msgs tf2_ros)
target_link_libraries(closed_loop_controller Eigen3::Eigen)

add_executable(base_link_cloud_filter_node ${M20}/sensors/base_link_cloud_filter_node.cpp)
ament_target_dependencies(base_link_cloud_filter_node rclcpp sensor_msgs)
add_executable(m20_pct ${PCT}/search/worker.cpp ${PCT}/search/a_star/a_star_search.cc)
target_compile_features(m20_pct PRIVATE cxx_std_17)
target_include_directories(m20_pct PRIVATE ${PCT}/search)
target_link_libraries(m20_pct Eigen3::Eigen)
install(FILES ${PCT}/search/LICENSE ${PCT}/search/NOTICE DESTINATION share/${PROJECT_NAME}/pct)
install(TARGETS m20_pct scan_planner_node closed_loop_controller base_link_cloud_filter_node
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY ${M20}/launch ${M20}/config ${UI}/web DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE)
install(FILES
  ${PCT}/m20_pct.py ${PCT}/stairwell_planner.py
  ${UI}/server/m20_floor_preview.py ${UI}/server/route_yaml.py
  ${M20}/runtime/m20_patrol.py ${M20}/runtime/m20_stair_terrain.py
  ${M20}/runtime/m20_collision_guard.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ${PCT}/preprocess/upstream/tomography
        DESTINATION lib/${PROJECT_NAME}/pct/preprocess/upstream
        PATTERN "__pycache__" EXCLUDE)
install(FILES
  ${PCT}/preprocess/pct_global.py ${PCT}/preprocess/centerline.py ${PCT}/preprocess/archive.py
  ${PCT}/preprocess/build.py ${PCT}/preprocess/cpu_backend.py
  DESTINATION lib/${PROJECT_NAME}/pct/preprocess)
install(PROGRAMS
  scripts/reference_path_publisher.py
  ${PCT}/validate_route.py ${PCT}/validate_map.py
  ${M20}/runtime/odom_to_tf.py ${M20}/runtime/twist_to_nav_cmd_bridge.py
  ${M20}/runtime/m20_basic_client.py ${M20}/runtime/m20_imu_relay.py
  ${M20}/runtime/m20_sensor_check.py ${M20}/runtime/m20_field_diag.py
  ${UI}/server/map_route_editor.py ${UI}/server/sim_mode3_route.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_m20_scan_windows test/test_m20_scan_windows.cpp)
  target_include_directories(test_m20_scan_windows PRIVATE ${M20}/sensors)
  ament_add_gtest(test_reference_path_utils test/test_reference_path_utils.cpp)
  target_include_directories(test_reference_path_utils PRIVATE include)
  ament_target_dependencies(test_reference_path_utils nav_msgs plan_env)
  target_link_libraries(test_reference_path_utils Eigen3::Eigen)
  set(_pytest_disable_plugin_autoload "$ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD}")
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} "1")
  ament_add_pytest_test(
    test_reference_path_publisher_unit
    test/test_reference_path_publisher_unit.py
    PYTHON_EXECUTABLE /usr/bin/python3
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  ament_add_pytest_test(
    test_m20_pipeline_unit
    test/test_m20_pipeline_unit.py
    PYTHON_EXECUTABLE /usr/bin/python3
    ENV PYTEST_DISABLE_PLUGIN_AUTOLOAD=1)
  set(ENV{PYTEST_DISABLE_PLUGIN_AUTOLOAD} "${_pytest_disable_plugin_autoload}")
  add_launch_test(test/test_planner_startup.py TIMEOUT 30)
  add_launch_test(test/test_reference_path_publisher_launch.py TIMEOUT 30)
  add_launch_test(test/test_waypoint_parameters.py TIMEOUT 30)
endif()

ament_package()
