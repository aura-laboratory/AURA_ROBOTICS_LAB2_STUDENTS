cmake_minimum_required(VERSION 3.8)
project(aura_lab2_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LandmarkObservation.msg"
  "msg/SensorFrame.msg"
  "msg/SlamEstimate.msg"
  DEPENDENCIES std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
