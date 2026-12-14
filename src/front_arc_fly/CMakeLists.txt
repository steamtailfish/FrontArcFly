cmake_minimum_required(VERSION 3.16)
project(front_arc_fly)
find_package(ament_cmake REQUIRED)
install(PROGRAMS setpoint_bridge.py takeoff.py land.py frontarc_node.py frontarc_view.py goal.py
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY frontarc DESTINATION lib/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(DIRECTORY launch config models DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(FILES THIRD_PARTY_LICENSES DESTINATION share/${PROJECT_NAME})
ament_package()
