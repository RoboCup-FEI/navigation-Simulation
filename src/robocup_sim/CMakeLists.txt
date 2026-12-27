cmake_minimum_required(VERSION 3.8)
project(robocup_sim)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/scan_no_hit_to_inf.py
  scripts/person_follower.py
  scripts/escort.py
  scripts/hesai_deskew.py
  scripts/hesai_lio_points.py
  scripts/lio_odom.py
  scripts/self_filter.py
  scripts/scan_merge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
