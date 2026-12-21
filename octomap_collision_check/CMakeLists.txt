cmake_minimum_required(VERSION 3.0.2)
project(octomap_collision_check)

find_package(catkin REQUIRED COMPONENTS
  roscpp octomap_msgs moveit_core tf tf_conversions eigen_conversions
  collision_checker_msgs jsk_recognition_msgs std_msgs visualization_msgs urdf)
find_package(choreonoid REQUIRED)
find_package(octomap REQUIRED)
catkin_package()

link_directories(${CHOREONOID_LIBRARY_DIRS})
add_executable(${PROJECT_NAME} src/octomap_collision_check.cpp)
set_property(TARGET ${PROJECT_NAME} PROPERTY CXX_STANDARD ${CHOREONOID_CXX_STANDARD})
target_include_directories(${PROJECT_NAME} PRIVATE
  ${catkin_INCLUDE_DIRS} ${CHOREONOID_INCLUDE_DIRS} ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES} ${CHOREONOID_BODY_LIBRARIES} ${OCTOMAP_LIBRARIES})
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
