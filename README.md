# timoo  ROS驱动

#### 依赖
使用前需参照[TimooLidarDriveSDK](http://192.168.9.120/timoo-software/timoolidardriversdk) 对驱动库进行安装

#### 操作方式

```bash 
# 修改雷达类型
打开/src目录下main.cpp, 修改device_config.lidar_type = <雷达类型枚举>; 
例如base::SensorType::TIMOO1550STD表示1550标准雷达
# 编译
catkin_make
# 激活环境
source devel/setup.bash
# 启动驱动
roslaunch timoo_ros_driver timoo16.launch
# 启动rviz
rviz -f timoo
```
