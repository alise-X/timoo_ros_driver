# timoo  ROS驱动

#### 1. TimooLidarDriveSDK安装
```bash 
(1)安装依赖库
sudo apt install libpcap-dev
(2)安装sdk
sudo dpkg -i package/{xxx.deb}
(3)sdk调用方法
如需在其他程序中调用本公司雷达的SDK，请按照以下方法配置并使用
export CMAKE_PREFIX_PATH=$CMAKE_PREFIX_PATH:/opt/timoo_lidar_driver  # 也可以写入~/.bashrc中

# CMakeLists.txt
find_package(TimooLidarDriverSDK REQUIRED)
include_directories(${TimooLidarDriverSDK_INCLUDE_DIRS})
link_libraries(${TimooLidarDriverSDK_LIBRARIES})
```
#### 2.ros驱动编译和运行

```bash 
# 修改雷达类型
打开/src目录下main.cpp, 修改device_config.lidar_type = <雷达类型枚举>; 
例如base::SensorType::TIMOO1550STD表示1550标准雷达
# 编译
catkin_make
# 激活环境
source devel/setup.bash
# 启动驱动
roslaunch timoo_ros_driver timoo.launch
# 启动rviz
rviz -f timoo
```
