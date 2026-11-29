#!/bin/bash
###robot teleop with imu and rqt tools###
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch abot_bringup bringup_with_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; rosrun teleop_twist_keyboard teleop_twist_keyboard.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; rosrun rqt_reconfigure rqt_reconfigure; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; rosrun rqt_plot rqt_plot; exec bash"'
