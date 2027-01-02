#!/bin/bash
# Refresh this repo from ~/cac_sim (where the code is developed and tested in Gazebo):
# copies the rover-side files and renames the package cac_sim -> cac_rover. Run from anywhere.
set -euo pipefail
SRC=~/cac_sim; DST=~/cac_rover
LAUNCH="rover_real rover_autonomy rtabmap nav sensor_mapping bridge_test"
SCRIPTS="rover_bridge fake_rover_base marker_localizer crater_detector arena_keepout autonomous_mission
 loader_mission competition_mission arena_layout gen_competition gen_terrain gen_markers yolo_obstacles
 nav_goal jetson_power_log safety_monitor preflight calibrate run_logger run_report trail_publisher
 encoder_gui speed_check tag_check tag_detector obstacle_stop bno085 bno_check
 depth_wall_mask bridge_check arm_bridge_check arm_motions"
rm -rf $DST/launch $DST/scripts $DST/config $DST/urdf $DST/meshes
mkdir -p $DST/launch $DST/scripts $DST/config $DST/urdf $DST/meshes
for f in $LAUNCH; do cp $SRC/launch/$f.launch.py $DST/launch/; done
for f in $SCRIPTS; do cp -p $SRC/scripts/$f.py $DST/scripts/; done
cp -p $SRC/scripts/jetson_setup.sh $SRC/scripts/laptop_setup.sh $SRC/scripts/rover_autostart.sh $DST/scripts/
cp -r $SRC/config/behavior_trees $DST/config/
cp $SRC/config/{nav2_rover.yaml,fastdds_large_images.xml,rover_real.rviz,rover_nav.rviz,sensor_mapping.rviz,slam_toolbox_rover.yaml} $DST/config/
cp $SRC/urdf/{cac_bot,rover}.urdf.xacro $DST/urdf/
cp -r $SRC/meshes/cac_bot $DST/meshes/
# package name
grep -rl cac_sim $DST/launch $DST/scripts $DST/urdf $DST/config | xargs -r sed -i 's/cac_sim_main/cac_rover/g; s/cac_sim/cac_rover/g'
# the Jetson drives cac_bot
sed -i "s/arg('model', default_value='rover', description=\"urdf\/<model>.urdf.xacro: 'rover' or 'cac_bot'\")/arg('model', default_value='cac_bot', description=\"urdf\/<model>.urdf.xacro: 'cac_bot' (the rover) or 'rover' (the old sim design)\")/" $DST/launch/rover_real.launch.py
grep -q "default_value='cac_bot', description=\"urdf" $DST/launch/rover_real.launch.py
# the arm package (bot_arm, from ~/cac_ws/src/bot_arm): its own ROS package in bot_arm/;
# jetson_setup.sh links it into the workspace (colcon does not look inside a package)
ARM=~/cac_ws/src/bot_arm
rm -rf $DST/bot_arm
mkdir -p $DST/bot_arm
cp -r $ARM/CMakeLists.txt $ARM/package.xml $ARM/README.md $ARM/config $ARM/firmware $ARM/launch \
      $ARM/meshes $ARM/scripts $ARM/tools $ARM/urdf $DST/bot_arm/
# the team's arm tools and sketch (copy of Caterpillar_2027's arm branch)
rm -rf $DST/caterpillar_arm
cp -r $SRC/caterpillar_arm $DST/
find $DST -name __pycache__ -prune -exec rm -rf {} +
echo exported
