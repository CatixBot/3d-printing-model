cmake_minimum_required(VERSION 3.8)
project(catixbot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)
install(FILES ../LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(model_geometry test/test_model.py)
  ament_add_pytest_test(gazebo_physics test/test_gazebo.py TIMEOUT 90)
endif()

ament_package()
