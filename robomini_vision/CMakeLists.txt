cmake_minimum_required(VERSION 3.16)
project(robomini_vision)

# 编译标准与告警选项
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)

# 核心算法库（不依赖 ROS，便于离线测试）
add_library(robomini_vision_core STATIC
  src/rune_detector.cpp
  src/pose_solver.cpp
  src/hub_tracker.cpp
  src/visualizer.cpp
)
target_compile_features(robomini_vision_core PUBLIC cxx_std_17)
target_include_directories(robomini_vision_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(robomini_vision_core PUBLIC ${OpenCV_LIBS})

ament_package()
