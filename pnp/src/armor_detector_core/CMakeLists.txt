cmake_minimum_required(VERSION 3.8)
project(armor_detector_core)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include ${OpenCV_INCLUDE_DIRS})

# 1. 编译成核心库
add_library(armor_core_lib SHARED src/armor_detector.cpp)
target_link_libraries(armor_core_lib ${OpenCV_LIBS})

# 2. 安装配置
install(TARGETS armor_core_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
 
ament_export_include_directories(include)
ament_export_libraries(armor_core_lib)
ament_package()
