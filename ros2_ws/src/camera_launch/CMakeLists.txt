# MIT License – see LICENSE in repo root
cmake_minimum_required(VERSION 3.8)
project(camera_launch)

find_package(ament_cmake REQUIRED)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install config files
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# Install the Python stereo-frame splitter (combined-frame dual-lens cameras)
install(PROGRAMS scripts/stereo_splitter.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
