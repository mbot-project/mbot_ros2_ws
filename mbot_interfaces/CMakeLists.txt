cmake_minimum_required(VERSION 3.8)
project(mbot_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED) 
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Encoders.msg"
  "msg/MotorPWM.msg"
  "msg/MotorVelocity.msg"
  "msg/BatteryADC.msg"
  "msg/Pose2DArray.msg"
  "msg/Box.msg"
  "msg/BoxArray.msg"
  "action/MoveForklift.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_package()
