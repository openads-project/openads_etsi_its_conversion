cmake_minimum_required(VERSION 3.8)
project(openads_etsi_its_conversion)

# compilation database required by the clang-tidy linter test
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(etsi_its_cam_msgs REQUIRED)
find_package(etsi_its_cpm_ts_msgs REQUIRED)
find_package(etsi_its_msgs_utils REQUIRED)
find_package(GeographicLib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(perception_msgs REQUIRED)
find_package(perception_msgs_utils REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_perception_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/conversion.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

# dependencies of the public header
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${etsi_its_cam_msgs_TARGETS}
  ${etsi_its_cpm_ts_msgs_TARGETS}
  ${perception_msgs_TARGETS}
  tf2_ros::tf2_ros
)

# dependencies of the implementation only
target_link_libraries(${PROJECT_NAME} PRIVATE
  etsi_its_msgs_utils::etsi_its_msgs_utils
  ${GeographicLib_LIBRARIES}
  ${geometry_msgs_TARGETS}
  perception_msgs_utils::perception_msgs_utils
  rclcpp::rclcpp
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_perception_msgs::tf2_perception_msgs
)

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(
  etsi_its_cam_msgs
  etsi_its_cpm_ts_msgs
  perception_msgs
  tf2_ros
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_clang_format_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/format/.clang-format)
  set(ament_cmake_clang_tidy_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/.clang-tidy)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/lint/ament_flake8.ini)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(${PROJECT_NAME}_test test/test_conversion.cpp)
  target_link_libraries(${PROJECT_NAME}_test
    ${PROJECT_NAME}
    ${geometry_msgs_TARGETS}
    perception_msgs_utils::perception_msgs_utils
    rclcpp::rclcpp
    tf2::tf2
    tf2_ros::tf2_ros
  )
endif()

ament_package()
