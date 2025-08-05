cmake_minimum_required(VERSION 3.0.2)
project(obstacledetector)

# 查找依赖
find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  pcl_ros
  pcl_conversions
  mavros_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
)

find_package(PCL 1.8 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp sensor_msgs pcl_ros pcl_conversions mavros_msgs
  DEPENDS PCL
)

# 包含路径
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# 可执行文件
add_executable(obstacledect_node  src/obstacledect_node.cpp)

# 链接库
target_link_libraries(obstacledect_node 
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

# 安装指令
install(TARGETS obstacledect_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)