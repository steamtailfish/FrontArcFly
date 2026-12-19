cmake_minimum_required(VERSION 3.16)
project(front_arc_fly)
find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rviz_default_plugins REQUIRED)

add_library(frontarc_depth_display SHARED depth_display.cpp)
target_link_libraries(frontarc_depth_display PRIVATE rviz_default_plugins::rviz_default_plugins
                                                    pluginlib::pluginlib)
pluginlib_export_plugin_description_file(rviz_common frontarc_plugins.xml)
install(TARGETS frontarc_depth_display LIBRARY DESTINATION lib)

install(PROGRAMS setpoint_bridge.py takeoff.py land.py frontarc_node.py frontarc_view.py goal.py
        DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY frontarc DESTINATION lib/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(DIRECTORY launch config models DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(FILES THIRD_PARTY_LICENSES DESTINATION share/${PROJECT_NAME})
ament_package()
