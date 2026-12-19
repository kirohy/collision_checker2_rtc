cmake_minimum_required(VERSION 3.0.2)
project(collision_checker_rtc)
find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs sensor_msgs collision_checker_msgs
  choreonoid_vclip choreonoid_qhull)
find_package(choreonoid REQUIRED)
catkin_package()
add_subdirectory(rtc/CollisionChecker)
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
