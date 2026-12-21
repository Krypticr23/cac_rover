cmake_minimum_required(VERSION 3.8)
project(bot_arm)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/servo_driver.py scripts/arm_cli.py scripts/arm_gui.py scripts/servo_lib.py scripts/arm_model.py
        DESTINATION lib/${PROJECT_NAME})
ament_package()
