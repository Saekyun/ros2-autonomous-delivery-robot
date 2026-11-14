cmake_minimum_required(VERSION 3.8)
project(delivery_robot_simulation)

find_package(ament_cmake REQUIRED)

# launch, 월드, 설정, 지도 파일 설치
install(
  DIRECTORY launch worlds config maps
  DESTINATION share/${PROJECT_NAME}
)

# 실행 스크립트 설치: ros2 run 으로 실행 가능
install(
  PROGRAMS
    scripts/delivery_mission.py
    scripts/cleanup.sh
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
