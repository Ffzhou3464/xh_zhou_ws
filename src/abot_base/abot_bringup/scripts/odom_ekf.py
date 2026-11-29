#!/usr/bin/env python
# -*- coding: utf-8 -*-

""" odom_ekf.py
    将 robot_pose_ekf 输出的 PoseWithCovarianceStamped 转为 nav_msgs/Odometry，
    同时通过连续帧位姿差分补全 twist 速度字段，供 move_base / AMCL 使用。
"""

import math
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovariance
from nav_msgs.msg import Odometry


class OdomEKF:
    def __init__(self):
        rospy.init_node('odom_ekf', anonymous=False)

        input_topic = rospy.get_param('~input', 'robot_pose_ekf/odom_combined')
        output_topic = rospy.get_param('~output', 'odom')
        self.publish_rate = rospy.get_param('~publish_rate', 30.0)

        self.ekf_pub = rospy.Publisher(output_topic, Odometry, queue_size=5)

        self.prev_pose = None
        self.prev_time = None
        self.last_pub_time = rospy.Time(0)

        rospy.loginfo("等待 EKF 融合位姿话题: %s", input_topic)
        rospy.wait_for_message(input_topic, PoseWithCovarianceStamped, timeout=10.0)

        rospy.Subscriber(input_topic, PoseWithCovarianceStamped, self._pose_callback)
        rospy.loginfo("已订阅 %s → 发布 %s (频率上限 %.1f Hz)", input_topic, output_topic, self.publish_rate)

    @staticmethod
    def _yaw_from_quat(q):
        """四元数 → yaw，避免引入 tf"""
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _compute_twist(self, pose, stamp):
        twist = TwistWithCovariance()

        if self.prev_pose is None or self.prev_time is None:
            self.prev_pose = pose
            self.prev_time = stamp
            return twist

        dt = (stamp - self.prev_time).to_sec()
        if dt <= 0.001:
            return twist

        dx = pose.position.x - self.prev_pose.position.x
        dy = pose.position.y - self.prev_pose.position.y
        twist.twist.linear.x = dx / dt
        twist.twist.linear.y = dy / dt

        prev_yaw = self._yaw_from_quat(self.prev_pose.orientation)
        curr_yaw = self._yaw_from_quat(pose.orientation)
        d_yaw = curr_yaw - prev_yaw
        twist.twist.angular.z = math.atan2(math.sin(d_yaw), math.cos(d_yaw)) / dt

        dt2 = dt * dt
        twist.covariance[0]  = 0.01 / dt2
        twist.covariance[7]  = 0.01 / dt2
        twist.covariance[14] = 0.01 / dt2
        twist.covariance[21] = 0.01 / dt2
        twist.covariance[28] = 0.01 / dt2
        twist.covariance[35] = 0.01 / dt2

        self.prev_pose = pose
        self.prev_time = stamp
        return twist

    def _pose_callback(self, msg):
        try:
            now = msg.header.stamp
            if (now - self.last_pub_time).to_sec() < 1.0 / self.publish_rate:
                return
            self.last_pub_time = now

            odom = Odometry()
            odom.header = msg.header
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose = msg.pose
            odom.twist = self._compute_twist(msg.pose.pose, msg.header.stamp)
            self.ekf_pub.publish(odom)
        except Exception as e:
            rospy.logerr("odom_ekf 转换失败: %s", str(e))


if __name__ == '__main__':
    try:
        OdomEKF()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr("odom_ekf 节点启动失败: %s", str(e))

