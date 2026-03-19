cmake_minimum_required(VERSION 3.8)
project(social_costmap_layer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)

add_library(social_costmap_layer SHARED
  src/social_costmap_layer.cpp
)

target_include_directories(social_costmap_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(social_costmap_layer
  rclcpp
  nav2_costmap_2d
  geometry_msgs
  pluginlib
)

pluginlib_export_plugin_description_file(nav2_costmap_2d social_costmap_layer.xml)

install(TARGETS social_costmap_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES social_costmap_layer.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
