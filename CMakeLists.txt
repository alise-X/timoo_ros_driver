cmake_minimum_required(VERSION 3.0.2)
project(timoo_ros_driver VERSION 0.0.1 LANGUAGES CXX)

#=======================================
# Custom Point Type (XYZI,XYZIRT)
#=======================================
set(POINT_TYPE XYZI)

## Compile variables
add_compile_options(-std=c++14)
set(CMAKE_EXPORT_COMPILE_COMMANDS on)
set(CMAKE_BUILD_TYPE  Release) # Release, Debug

#========================
# Point Type Definition
#========================
if(${POINT_TYPE} STREQUAL "XYZI")
  add_definitions(-DPOINT_TYPE_XYZI)
  message(STATUS "Point type is XYZI")
elseif(${POINT_TYPE} STREQUAL "XYZIRT")
  add_definitions(-DPOINT_TYPE_XYZIRT)
  message(STATUS "Point type is XYZIRT")
endif()

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
	sensor_msgs
	rosbag
	pcl_ros
  cv_bridge
  sensor_msgs
)

## For third library

## Find pcl lib
find_package(PCL REQUIRED)
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
include_directories(${PCL_INCLUDE_DIRS})

# Find yaml lib
find_package(yaml-cpp REQUIRED)
message(STATUS "YAML_CPP version: ${yaml-cpp_VERSION}")
include_directories(${YAML_CPP_INCLUDE_DIR})

###########
## Build ##
###########


catkin_package(CATKIN_DEPENDS std_msgs sensor_msgs )

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)
# Find tm_driver lib
find_package(TimooLidarDriverSDK REQUIRED)
include_directories(${TimooLidarDriverSDK_INCLUDE_DIRS})
link_libraries(${TimooLidarDriverSDK_LIBRARIES})


# The recommended prefix ensures that target names across packages don't collide
add_executable(tm_ros_driver_node 
  src/main.cpp
)

target_link_libraries(tm_ros_driver_node
  yaml-cpp
  ${catkin_LIBRARIES}
	${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  # timoo_driver
)




