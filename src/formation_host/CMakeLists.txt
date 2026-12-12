cmake_minimum_required(VERSION 3.0.2)
project(formation_host)

find_package(catkin REQUIRED COMPONENTS
  actionlib_msgs
  formation_msgs
  geometry_msgs
  nav_msgs
  rospy
  std_msgs
  visualization_msgs
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS
    actionlib_msgs
    formation_msgs
    geometry_msgs
    nav_msgs
    rospy
    std_msgs
    visualization_msgs
)

catkin_install_python(PROGRAMS
  scripts/host_control_ui.py
  scripts/group_gather_coordinator.py
  scripts/shape_task_supervisor.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_group_gather.py)
endif()
