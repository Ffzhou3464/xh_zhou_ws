#!/usr/bin/env python
# coding: utf-8

import rospy
from geometry_msgs.msg import Twist
import time

def move_robot(linear_x, linear_y, angular_z, duration):
    # 初始化节点
    rospy.init_node('move_robot_node', anonymous=True)
    # 创建速度话题发布者
    velocity_publisher = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(10)  # 10Hz

    # 创建速度消息
    vel_msg = Twist()
    vel_msg.linear.x = linear_x
    vel_msg.linear.y = linear_y
    vel_msg.angular.z = angular_z

    # 记录开始时间
    start_time = time.time()

    # 按指定时长发布速度
    while not rospy.is_shutdown() and (time.time() - start_time) < duration:
        velocity_publisher.publish(vel_msg)
        # 替换 f-string 为 str.format()
        remaining_time = duration - (time.time() - start_time)
        rospy.loginfo("正在移动: linear_x={}, angular_z={}, 剩余时间: {:.1f}s".format(
            linear_x, angular_z, remaining_time))
        rate.sleep()

    # 停止机器人（发布零速度）
    stop_msg = Twist()
    velocity_publisher.publish(stop_msg)
    rospy.loginfo("已停止移动")

if __name__ == '__main__':
    try:
        # 阶段1：向前移动 3 秒
        rospy.loginfo("阶段1：向前移动 3 秒")
        move_robot(linear_x=0.2, linear_y=0.0, angular_z=0.0, duration=10)

        # 阶段2：原地旋转 2 秒
        rospy.loginfo("阶段2：原地旋转 2 秒")
        move_robot(linear_x=0.0, linear_y=0.0, angular_z=0.5, duration=10)

        # 阶段3：向后移动 2 秒（可选）
        rospy.loginfo("阶段3：向后移动 2 秒")
        move_robot(linear_x=-0.1, linear_y=0.0, angular_z=0.0, duration=10)

        rospy.loginfo("所有阶段执行完成！")

    except rospy.ROSInterruptException:
        pass