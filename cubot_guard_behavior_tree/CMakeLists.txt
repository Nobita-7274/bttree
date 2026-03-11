cmake_minimum_required(VERSION 3.8)
project(cubot_guard_behavior_tree)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# =============================================================================
# Dependencies
# =============================================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

set(dependencies
  rclcpp
  rclcpp_action
  behaviortree_cpp
  nav2_behavior_tree
  nav2_msgs
  std_msgs
  geometry_msgs
  rcl_interfaces
)

# =============================================================================
# BT Plugin Library - 所有自定义行为树节点
# =============================================================================
add_library(cubot_guard_bt_plugins SHARED
  # 原有节点
  src/condition_dynamic_recover.cpp
  # 条件节点
  src/plugins/condition/check_hp.cpp
  src/plugins/condition/check_referee_status.cpp
  src/plugins/condition/check_rfid.cpp
  # 动作节点
  src/plugins/action/toggle_obstacle_avoidance.cpp
  src/plugins/action/spin_defense.cpp
)

target_include_directories(cubot_guard_bt_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(cubot_guard_bt_plugins ${dependencies})

# =============================================================================
# Install
# =============================================================================
install(TARGETS cubot_guard_bt_plugins
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# 安装行为树 XML 文件
install(DIRECTORY behavior_trees/
  DESTINATION share/${PROJECT_NAME}/behavior_trees
)

# Export for Nav2 to find the plugins
ament_export_include_directories(include)
ament_export_libraries(cubot_guard_bt_plugins)
ament_export_dependencies(${dependencies})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
