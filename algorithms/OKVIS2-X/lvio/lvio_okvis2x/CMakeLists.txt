cmake_minimum_required(VERSION 3.0.2)
project(lvio_okvis2x)

# Scripts only (scripts/, copied in by the Dockerfile): roslaunch finds them in the package folder.
find_package(catkin REQUIRED)
catkin_package()
