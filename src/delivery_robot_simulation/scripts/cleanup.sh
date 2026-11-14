#!/usr/bin/env bash
# 이전 실행에서 남은 Gazebo, 브리지, Nav2, RViz 프로세스를 정리한다.
# Gazebo가 두 개 떠 있으면 센서 시각이 뒤섞여 주행이 실패하므로,
# launch를 다시 켜기 전에 항상 실행한다.

pkill -f "ros2 launch delivery_robot_simulation" 2>/dev/null
sleep 2
pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -f "parameter_bridge|nav2_|robot_state_publisher|rviz2" 2>/dev/null
sleep 1

left=$(pgrep -af "gz sim|nav2_|parameter_bridge|rviz2")
if [ -n "$left" ]; then
  echo "아직 남은 프로세스가 있습니다. 한 번 더 실행해 주세요:"
  echo "$left"
  exit 1
fi
echo "정리 완료"
