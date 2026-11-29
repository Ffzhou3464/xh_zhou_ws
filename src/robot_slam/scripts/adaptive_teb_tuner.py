#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
一体化自适应TEB调参节点（Python 2.7 兼容）
"""
import rospy
import math
import numpy as np
from dynamic_reconfigure.client import Client
from move_base_msgs.msg import MoveBaseActionResult
from sensor_msgs.msg import LaserScan

class AdaptiveTEBTuner:
    def __init__(self):
        # 连接TEB动态调参服务器
        self.teb_client = Client('/move_base/TebLocalPlannerROS', timeout=10)
        rospy.loginfo("Connected to TEB dynamic reconfigure server")

        # 从私有命名空间加载所有参数
        self.front_params  = rospy.get_param("~task_params/front", {})
        self.rear_params   = rospy.get_param("~task_params/rear", {})
        self.narrow_params = rospy.get_param("~narrow_params", {})

        detection = rospy.get_param("~detection", {})
        self.side_threshold = detection.get("side_threshold", 0.12)
        self.narrow_angle_range = detection.get("narrow_angle_range", 30)
        self.hysteresis = detection.get("hysteresis", 0.03)

        self.switch_after_goal = rospy.get_param("~task_switch/switch_after_goal", 4)

        # 状态变量
        self.current_base_params = self.front_params.copy()
        self.goal_count = 0
        self.current_task_mode = "front"
        self.in_narrow = False

        # 订阅导航结果与激光
        rospy.Subscriber('/move_base/result', MoveBaseActionResult, self.result_cb)
        scan_topic = rospy.get_param("~scan_topic", "/scan_filtered")
        rospy.Subscriber(scan_topic, LaserScan, self.scan_cb)

        rospy.loginfo("Adaptive TEB Tuner ready. Task mode: FRONT")
        self.teb_client.update_configuration(self.current_base_params)

    def result_cb(self, msg):
        if msg.status.status == 3:  # 成功到达
            self.goal_count += 1
            rospy.loginfo("Goal %d reached.", self.goal_count)
            if self.goal_count == self.switch_after_goal and self.current_task_mode == "front":
                rospy.logwarn("Task phase switch to REAR (narrow area baseline).")
                self.current_task_mode = "rear"
                self.current_base_params = self.rear_params.copy()
                if not self.in_narrow:
                    self.teb_client.update_configuration(self.current_base_params)

    def scan_cb(self, msg):
        if len(msg.ranges) == 0:
            return
        left_min, right_min = self._get_side_distances(msg)
        is_narrow_now = (left_min < self.side_threshold) and (right_min < self.side_threshold)

        if is_narrow_now and not self.in_narrow:
            rospy.logwarn("Narrow passage detected! Activating extreme reverse mode.")
            self.teb_client.update_configuration(self.narrow_params)
            self.in_narrow = True
        elif not is_narrow_now and self.in_narrow:
            if left_min > (self.side_threshold + self.hysteresis) and \
               right_min > (self.side_threshold + self.hysteresis):
                rospy.loginfo("Narrow passage cleared. Restoring current task params.")
                self.teb_client.update_configuration(self.current_base_params)
                self.in_narrow = False

    def _get_side_distances(self, scan_msg):
        angle_min = scan_msg.angle_min
        angle_increment = scan_msg.angle_increment
        ranges = scan_msg.ranges
        left_dists, right_dists = [], []
        for i, r in enumerate(ranges):
            if np.isinf(r) or np.isnan(r):
                continue
            angle = angle_min + i * angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))
            if 0 < angle <= math.radians(self.narrow_angle_range):
                left_dists.append(r)
            elif -math.radians(self.narrow_angle_range) <= angle < 0:
                right_dists.append(r)
        left_min = min(left_dists) if left_dists else float('inf')
        right_min = min(right_dists) if right_dists else float('inf')
        return left_min, right_min

if __name__ == '__main__':
    rospy.init_node('adaptive_teb_tuner')
    AdaptiveTEBTuner()
    rospy.spin()
