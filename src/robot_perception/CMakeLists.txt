cmake_minimum_required(VERSION 3.8)
project(robot_perception)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

option(BUILD_PIRACER_VO_DIAGNOSTICS "Build the optional physical RGB-D VO diagnostics" OFF)
if(BUILD_PIRACER_VO_DIAGNOSTICS)
  find_package(nav_msgs REQUIRED)
  find_package(rcl REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(RTABMap REQUIRED COMPONENTS core)
  add_library(piracer_vo_diagnostics SHARED src/vo_diagnostics.cpp)
  target_compile_features(piracer_vo_diagnostics PRIVATE cxx_std_17)
  ament_target_dependencies(piracer_vo_diagnostics nav_msgs rcl sensor_msgs std_msgs)
  target_link_libraries(piracer_vo_diagnostics rtabmap::core ${CMAKE_DL_LIBS})
  install(TARGETS piracer_vo_diagnostics LIBRARY DESTINATION lib/${PROJECT_NAME})
endif()

install(PROGRAMS
  scripts/yolo11n_node
  scripts/suitcase_point_node
  scripts/obstacle_scan_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES LICENSE
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_detection_pipeline test/test_detection_pipeline.py)
  ament_add_pytest_test(test_rgbd_geometry test/test_rgbd_geometry.py)
  ament_add_pytest_test(test_target_point test/test_target_point.py)
  ament_add_pytest_test(test_yolo_timing test/test_yolo_timing.py)
  ament_add_pytest_test(test_ros_messages test/test_ros_messages.py)
  ament_add_pytest_test(test_opencv_dnn test/test_opencv_dnn.py)
  ament_add_pytest_test(test_obstacle_scan test/test_obstacle_scan.py)
endif()

ament_package()
