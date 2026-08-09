cmake_minimum_required(VERSION 3.8)
project(robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# 安装 URDF/Xacro 模型文件
install(DIRECTORY urdf
  DESTINATION share/${PROJECT_NAME}
)

# 安装 RViz 配置
install(DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
