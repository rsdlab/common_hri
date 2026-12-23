cmake_minimum_required(VERSION 3.8)
project(common_hri_ros2)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  script/Approach.py
  script/Leave.py
  script/Move.py
  script/Navigation.py
  script/Touch.py
  script/Speech_Recognition.py
  script/Speech_Synthesis.py
  script/Touch.py
  script/Object_Grasping.py
  script/Object_Release.py
  script/Mainengine_ros2.py
  script/profile_manager.py
  script/condition_generator.py
  script/condition_properties.py
  script/condition_parser.py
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
  component_profiles
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

	ament_add_pytest_test(
		test_condition
		test/test_condition.py
	)

	ament_add_pytest_test(
		test_profile_condition
		test/test_profile_condition.py
	)
endif()

ament_package()
