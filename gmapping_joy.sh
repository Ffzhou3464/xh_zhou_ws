#!/bin/bash
###gmapping with abot - 键盘+手柄双遥控版###
# 建图一键启动: roscore -> 底盘 -> gmapping -> RViz -> 键盘 -> 手柄
# 启动: ~/xh_zhou_ws/gmapping_joy.sh
# 提示1: roscore 标签页是系统电源，启动后不要关闭
# 提示2: 若报 "roscore cannot run as another roscore/master is already running"
#        说明系统已在运行，直接使用即可，不要重复启动
# 提示3: 键盘和手柄同时只能用一个控制车，另一个不要碰
# 注意: gnome-terminal 命令必须保持完整一行，勿用 \ 折行（跨系统拷贝会断）

gnome-terminal --window --title="abot: roscore" -e "bash -c \"source /opt/ros/melodic/setup.bash; roscore; exec bash\"" --tab --title="abot: 底盘" -e "bash -c \"sleep 3; source ~/xh_zhou_ws/devel/setup.bash; roslaunch abot_bringup robot_with_imu.launch; exec bash\"" --tab --title="abot: 建图" -e "bash -c \"sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch robot_slam gmapping.launch; exec bash\"" --tab --title="abot: RViz" -e "bash -c \"sleep 4; source ~/xh_zhou_ws/devel/setup.bash; roslaunch robot_slam view_mapping.launch; exec bash\"" --tab --title="abot: 键盘" -e "bash -c \"sleep 4; source /opt/ros/melodic/setup.bash; rosrun teleop_twist_keyboard teleop_twist_keyboard.py; exec bash\"" --tab --title="abot: 手柄" -e "bash -c \"sleep 4; source /opt/ros/melodic/setup.bash; source ~/xh_zhou_ws/devel/setup.bash; roslaunch teleop_twist_joy teleop.launch joy_config:=xbox; exec bash\""
