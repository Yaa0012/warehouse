cmake_minimum_required(VERSION 3.8)
project(armor_detector_ros)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(armor_interfaces REQUIRED)
find_package(armor_detector_core REQUIRED)

add_executable(detector_node src/detector_node.cpp)

# 这里的依赖包含了你刚才定义的接口和核心库
ament_target_dependencies(detector_node 
  rclcpp 
  sensor_msgs 
  cv_bridge 
  OpenCV 
  armor_interfaces 
  armor_detector_core
)

# 明确指出链接核心库
target_link_libraries(detector_node "/home/gyp/桌面/rm_auto_aim_ws/install/armor_detector_core/lib/libarmor_core_lib.so")

install(TARGETS detector_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
