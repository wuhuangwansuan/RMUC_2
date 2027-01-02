cmake_minimum_required(VERSION 3.5)
project(robot_description27)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
    launch
    params
    resource
    rviz

    DESTINATION share/${PROJECT_NAME}/
)

ament_package()
