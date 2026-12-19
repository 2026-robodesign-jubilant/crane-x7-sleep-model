cmake_minimum_required(VERSION 3.8)
project(arm_control)

find_package(ament_cmake REQUIRED)

# ノードは Python スクリプトのまま lib/arm_control へ置く（ros2 run arm_control <名前>.py）。
# スクリプト同士は同じフォルダにある前提で import しているので、simulation/ のものも同じ場所へ入れる。
install(PROGRAMS
  activity_monitor.py
  drowsiness_expression.py
  drowsiness_node.py
  hardware_sleep_expression.py
  led_node.py
  led_serial_node.py
  ping_dynamixel.py
  readonly_joint_states.py
  sleep_expression.py
  sleep_motion_server.py
  webcam_publisher.py
  simulation/activity_plot.py
  simulation/led_viewer.py
  simulation/tip_scene.py
  DESTINATION lib/${PROJECT_NAME}
)

# 単体では起動しない、ノードから import される部品。
# wave_wake_node.py は MediaPipe の venv の python で動かすので、ros2 run の対象にしない（wave_webcam.launch.py から起動する）。
install(FILES
  readonly_dynamixel.py
  wave_detector.py
  wave_wake_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # colcon test で単体テストを走らせる。どれも実機・Gazebo・カメラを使わない。
  find_package(ament_cmake_pytest REQUIRED)
  file(GLOB arm_control_tests CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.py"
    "${CMAKE_CURRENT_SOURCE_DIR}/simulation/test_*.py"
  )
  foreach(test_file ${arm_control_tests})
    get_filename_component(test_name ${test_file} NAME_WE)
    ament_add_pytest_test(${test_name} ${test_file} TIMEOUT 120)
  endforeach()
endif()

ament_package()
