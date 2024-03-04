cmake_minimum_required(VERSION 3.8)
project(tf2_ad2etsi_converters)

find_package(ros_environment REQUIRED QUIET)
set(ROS_VERSION $ENV{ROS_VERSION})
add_compile_definitions(ROS_VERSION=$ENV{ROS_VERSION})
add_compile_definitions(ROS_DISTRO=$ENV{ROS_DISTRO})

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ad2etsi_converters REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(TARGET_NAME ${PROJECT_NAME})

add_library(${TARGET_NAME} INTERFACE)

target_include_directories(${TARGET_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# ament_target_dependencies(${TARGET_NAME}
#   ad2etsi_converters
#   rclcpp
#   tf2
#   tf2_ros
# )

ament_export_targets(${TARGET_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(ad2etsi_converters rclcpp tf2 tf2_ros)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  ${TARGET_NAME}
  EXPORT ${TARGET_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)




if(BUILD_TESTING)
  # Dont use ament_clang_auto as that would include ament_clang_tidy, which needs the package to be built.
  # But this header-only library does not need to be built.
  find_package(ament_cmake_clang_format REQUIRED)

  # define ament_lint config files
  set(ament_cmake_clang_format_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/../.vscode/format/.clang-format)
  
endif()


ament_package()
