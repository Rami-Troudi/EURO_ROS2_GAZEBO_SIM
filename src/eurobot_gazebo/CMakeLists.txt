cmake_minimum_required(VERSION 3.8)
project(eurobot_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(DIRECTORY worlds/
  DESTINATION share/${PROJECT_NAME}/worlds
)

install(DIRECTORY materials/
  DESTINATION share/${PROJECT_NAME}/materials
)

# Gazebo resolves the playmat texture relative to the installed world file,
# so keep a copy under worlds/materials as well.
install(DIRECTORY materials/
  DESTINATION share/${PROJECT_NAME}/worlds/materials
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
