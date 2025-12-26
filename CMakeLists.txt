cmake_minimum_required(VERSION 3.8)
project(timoo_ros_driver VERSION 0.0.1 LANGUAGES CXX)

# =====================================================
# 基本配置
# =====================================================
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 点云类型
set(POINT_TYPE XYZIRT CACHE STRING "Point cloud type: XYZI or XYZIRT")
set_property(CACHE POINT_TYPE PROPERTY STRINGS XYZI XYZIRT)

# 手动选择 ROS 版本（必须二选一）
option(USE_ROS1 "Build with ROS1 (catkin)" ON)
option(USE_ROS2 "Build with ROS2 (ament)" OFF)

if(USE_ROS1 AND USE_ROS2)
  message(FATAL_ERROR "USE_ROS1 and USE_ROS2 cannot be enabled at the same time")
endif()

if(NOT USE_ROS1 AND NOT USE_ROS2)
  message(FATAL_ERROR "Please enable one: -DUSE_ROS1=ON or -DUSE_ROS2=ON")
endif()

if(USE_ROS2)
  message(STATUS "======================================")
  message(STATUS "  Building Timoo Driver for ROS2")
  message(STATUS "======================================")
else()
  message(STATUS "======================================")
  message(STATUS "  Building Timoo Driver for ROS1")
  message(STATUS "======================================")
endif()

# =====================================================
# 点云类型宏
# =====================================================
if(POINT_TYPE STREQUAL "XYZI")
  add_compile_definitions(POINT_TYPE_XYZI)
elseif(POINT_TYPE STREQUAL "XYZIRT")
  add_compile_definitions(POINT_TYPE_XYZIRT)
else()
  message(FATAL_ERROR "Unsupported POINT_TYPE: ${POINT_TYPE}")
endif()

# =====================================================
# 第三方库（通用）
# =====================================================
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)

# =====================================================
# Timoo SDK（源码方式编译）
# =====================================================
add_subdirectory(third_party/TimooLidarDriverSDK)

# =====================================================
# ROS2 (ament)
# =====================================================
if(USE_ROS2)

  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(pcl_conversions REQUIRED)

  add_executable(timoo_ros_driver_node
    src/main.cpp
  )

  # ⭐ 关键：给 main.cpp 定义 USE_ROS2
  target_compile_definitions(timoo_ros_driver_node PRIVATE USE_ROS2)

  target_include_directories(timoo_ros_driver_node PRIVATE
    include
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    third_party/TimooLidarDriverSDK/include
  )

  ament_target_dependencies(timoo_ros_driver_node
    rclcpp
    std_msgs
    sensor_msgs
    pcl_conversions
  )

  target_link_libraries(timoo_ros_driver_node
    TimooLidarDriverSDK
    ${PCL_LIBRARIES}
    yaml-cpp
    ${OpenCV_LIBRARIES}
  )

  install(TARGETS timoo_ros_driver_node
    DESTINATION lib/${PROJECT_NAME}
  )

  install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)


  ament_package()

# =====================================================
# ROS1 (catkin)
# =====================================================
else()

  find_package(catkin REQUIRED COMPONENTS
    roscpp
    std_msgs
    sensor_msgs
    pcl_ros
  )

  catkin_package()

  add_executable(timoo_ros_driver_node
    src/main.cpp
  )

  # ⭐ 关键：给 main.cpp 定义 USE_ROS1
  target_compile_definitions(timoo_ros_driver_node PRIVATE USE_ROS1)

  target_include_directories(timoo_ros_driver_node PRIVATE
    include
    ${catkin_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    third_party/TimooLidarDriverSDK/include
  )

  target_link_libraries(timoo_ros_driver_node
    ${catkin_LIBRARIES}
    TimooLidarDriverSDK
    ${PCL_LIBRARIES}
    yaml-cpp
    ${OpenCV_LIBRARIES}
  )

  install(TARGETS timoo_ros_driver_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )

endif()
