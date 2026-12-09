cmake_minimum_required(VERSION 3.8)
project(robot_perception)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/yolo11n_node
  scripts/suitcase_point_node
  scripts/obstacle_scan_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES LICENSE
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_rgbd_geometry test/test_rgbd_geometry.py)
  ament_add_pytest_test(test_target_point test/test_target_point.py)
endif()

ament_package()
