cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################
find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# 修正头文件路径（之前拼写错误：includefip → include）
set(SMALL_GICP_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../small_gicp/include)
include_directories(${SMALL_GICP_INCLUDE_DIR})

###########
## Build ##
###########
ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

# 直接链接 small_gicp 库文件（用绝对路径，避免找不到）
target_link_libraries(${PROJECT_NAME}
  OpenMP::OpenMP_CXX
  /home/miku/ros_ws/install/small_gicp/lib/libsmall_gicp.so  # 直接指定库文件绝对路径
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############
if(BUILD_TESTING)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############
ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
)
