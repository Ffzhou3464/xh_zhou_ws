###gmapping with abot###
gnome-terminal --window -e 'bash -c "roscore; exec bash"' \
--tab -e 'bash -c "sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch abot_bringup robot_with_imu.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch robot_slam navigation.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source /opt/ros/melodic/setup.bash; source /home/abot/orbbec_ws/devel/setup.bash; source ~/xh_zhou_ws/devel/setup.bash; export ROS_MASTER_URI=http://localhost:11311; roslaunch orbbec_camera astra.launch > /tmp/orbbec_run.log 2>&1 & for i in $(seq 1 30); do if timeout 5 rostopic echo -n 1 /camera/color/image_raw >/dev/null 2>&1; then echo CAMERA_IMAGE_READY; exec roslaunch track_tag camera_bridge.launch; fi; sleep 1; done; echo CAMERA_IMAGE_TIMEOUT >&2; exit 1"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch track_tag ar_track_camera.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch abot_vlm vlm_node.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; until rostopic list 2>/dev/null | grep -q usb_cam/image_raw; do sleep 2; done; sleep 3; rosrun ocr_detect ocr_detect.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch robot_slam multi_goal.launch; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; rosrun TTS_audio TTS.py; exec bash"' \
--tab -e 'bash -c "sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch robot_voice iat_publish.launch; exec bash"' \
--tab -e 'bash -c "sleep 5; source ~/xh_zhou_ws/devel/setup.bash; rosrun robot_slam voice_filter.py; exec bash"' \

#--tab -e 'bash -c "sleep 5; source ~/xh_zhou_ws/devel/setup.bash; rosrun robot_slam  adaptive_teb_tuner.launch; exec bash"'\
