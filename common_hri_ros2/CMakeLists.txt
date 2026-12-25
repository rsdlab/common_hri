cmake_minimum_required(VERSION 3.8)
project(common_hri_ros2)

find_package(ament_cmake REQUIRED)
# Dependencies for ROS 2 message generation
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Generate ROS 2 message interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RoisIdentifier.msg"
  "msg/RlsPosition.msg"
  "msg/RlsPositionElement.msg"
  "msg/RlsData.msg"
  "msg/ParameterValue.msg"
  "msg/Parameter.msg"
  "msg/ParameterList.msg"
  DEPENDENCIES geometry_msgs
)

install(PROGRAMS
  script/Approach.py
  script/Leave.py
  script/Move.py
  script/Navigation.py
  script/Speech_Recognition.py
  script/Speech_Synthesis.py
  script/Touch.py
  script/Object_Grasping.py
  script/Object_Release.py
  script/Mainengine_ros2.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
	hri.xml
  robot.yaml
  setting.yaml
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  yaml
  config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Export runtime dependencies for generated messages
ament_export_dependencies(rosidl_default_runtime)
ament_package()
