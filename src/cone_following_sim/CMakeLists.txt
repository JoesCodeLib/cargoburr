cmake_minimum_required(VERSION 3.8)
project(cone_following_sim)

find_package(ament_cmake REQUIRED)

# Install models, worlds, and scripts so they can be found via share/
install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models)
install(DIRECTORY worlds/ DESTINATION share/${PROJECT_NAME}/worlds)
install(PROGRAMS scripts/generate_course.py
  DESTINATION share/${PROJECT_NAME}/scripts)

ament_package()
