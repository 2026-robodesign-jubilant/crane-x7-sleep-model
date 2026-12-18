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
  wave_wake_node.py
  webcam_publisher.py
  simulation/activity_plot.py
  simulation/led_viewer.py
  simulation/tip_scene.py
  DESTINATION lib/${PROJECT_NAME}
)

# 単体では起動しない、ノードから import される部品。
install(FILES
  readonly_dynamixel.py
  wave_detector.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
