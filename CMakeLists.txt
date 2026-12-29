cmake_minimum_required(VERSION 3.8)
project(cac_rover)

find_package(ament_cmake REQUIRED)

# Launch files find the Python nodes in share/cac_rover/scripts (next to launch/), so
# they work with and without --symlink-install; the nodes import each other as siblings.
install(DIRECTORY launch urdf meshes scripts config DESTINATION share/${PROJECT_NAME}
        USE_SOURCE_PERMISSIONS)

# The small test bot (testbot/README.md). `ros2 launch cac_rover testbot.launch.py` finds
# testbot/launch by itself; a second copy in launch/ would make the name ambiguous.
install(DIRECTORY testbot DESTINATION share/${PROJECT_NAME}
        USE_SOURCE_PERMISSIONS
        PATTERN "__pycache__" EXCLUDE PATTERN ".pytest_cache" EXCLUDE)

# `ros2 run cac_rover rover_bridge.py` and the launch files' Node(package='cac_rover', ...)
install(PROGRAMS scripts/rover_bridge.py scripts/fake_rover_base.py scripts/nav_goal.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
