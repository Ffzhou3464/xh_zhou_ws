###gmapping with abot###
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch abot_bringup robot_with_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch abot_bringup shoot.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; source ~/xh_zhou_ws/devel/setup.bash; rosrun TTS_audio TTS.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch robot_slam navigation_shoot.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch track_tag usb_cam_with_calibration.launch; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch track_tag ar_track_camera.launch; exec bash"' \
--tab -e 'bash -c "sleep 10; source ~/xh_zhou_ws/devel/setup.bash; roslaunch robot_slam multi_goal_shoot_2025.launch  ; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; rosrun robot_slam voice_parser.py  ; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; rosrun robot_voice  iat_publish  ; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch find_object_2d find_object_2d_shoot.launch; exec bash"' \



