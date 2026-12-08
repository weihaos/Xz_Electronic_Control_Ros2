cmake_minimum_required(VERSION 3.0.2)
project(swerve_vehicle_description)

find_package(catkin REQUIRED)
catkin_package()

install(DIRECTORY meshes urdf config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)


