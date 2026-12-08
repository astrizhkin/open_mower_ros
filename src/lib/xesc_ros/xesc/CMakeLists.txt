cmake_minimum_required(VERSION 3.16)
project(xesc)

# ROS 2 metapackage, same job as the catkin `catkin_metapackage()` it replaces: install the
# family as a unit and build nothing itself. No tests, no targets, no exports — an ament
# metapackage is its manifest plus this four-line file.

find_package(ament_cmake REQUIRED)

ament_package()
