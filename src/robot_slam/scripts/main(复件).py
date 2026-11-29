#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# Copyright (c) [Zachary]
# 机器人比赛全自主导航系统 - 鲁棒修复版
#
# 修复清单:
# 1. 近距离直接入库 close_range_direct_entry (致命: 九宫格入口重叠找不到路)
# 2. obstacle_park_front_max > front_stop_dist (致命: 原来停不好就后退)
# 3. 入库末端放宽安全距离 apply_laser_safety_relaxed (致命: 盒墙当障碍)
# 4. max_block_count 从2改4 + 柔性观察期 (致命: 0.1秒就后退)
# 5. raw_input 兼容 roslaunch (致命: EOFError崩溃)
# 6. direct_drive_to_entry 分段限速 (性能: 冲停打滑)
# 7. 柔性停车 publish_soft_stop + stop_robot(gentle) (性能: 急停打滑)
# 8. 点云采集降频缓存 (性能: 减少TF+遍历)
# 9. 入口评分缓存 (性能: 位姿没变复用评分)
# 10. enable_backoff_escape 可选关闭后退脱困

import math
import rospy
import tf
import actionlib
from actionlib_msgs.msg import *
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from sensor_msgs.msg import LaserScan, Imu
from tf_conversions import transformations
from math import pi
from std_msgs.msg import String
import sys
import os
import traceback
from std_srvs.srv import Trigger, TriggerRequest
from abot_vlm.srv import LLMQuery
from TTS_audio.srv import StringService, StringServiceRequest

music_end_path = "/home/abot/xh_zhou_ws/src/robot_slam/end_voice/1.mp3"

llm_to_point_mapping = {
    31: 0, 32: 1, 33: 2,
    40: 3, 41: 4, 42: 5,
    49: 6, 50: 7, 51: 8
}


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_to_quat(yaw):
    return tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)


class navigation_demo:
    def __init__(self):
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)
        self.arrive_pub = rospy.Publisher('/voiceWords', String, queue_size=10)
        self.wakeup_pub = rospy.Publisher('voiceWakeup', String, queue_size=10)

        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        self.move_base.wait_for_server(rospy.Duration(60))

        self.ocr_detection_service = rospy.ServiceProxy('/ocr_detection', Trigger)
        self.llm_query = rospy.ServiceProxy('llm_query', LLMQuery)
        self.tts_service = rospy.ServiceProxy('tts_service', StringService)

        self.voice_sub = rospy.Subscriber('/voice_filtered', String, self.voice_callback, queue_size=10)
        self.start_flag = False

        # --- 精停参数 ---
        self.enable_direct_center = rospy.get_param("~enable_direct_center", True)
        self.direct_center_timeout = rospy.get_param("~direct_center_timeout", 15.0)
        self.direct_center_tolerance = rospy.get_param("~direct_center_tolerance", 0.07)
        self.skip_direct_if_path_blocked = rospy.get_param("~skip_direct_if_path_blocked", True)
        self.current_path_width = rospy.get_param("~current_path_width", 0.38)
        self.current_path_min_points = int(rospy.get_param("~current_path_min_points", 4))

        self.entry_offset = rospy.get_param("~entry_offset", 0.45)
        self.xy_tolerance = rospy.get_param("~xy_tolerance", 0.06)
        self.enable_entry_recognition = rospy.get_param("~enable_entry_recognition", True)

        self.target_box_half_size = rospy.get_param("~target_box_half_size", 0.24)
        self.side_detect_width = rospy.get_param("~side_detect_width", 0.12)
        self.side_detect_min_points = int(rospy.get_param("~side_detect_min_points", 10))

        self.enable_opening_circle_detect = rospy.get_param("~enable_opening_circle_detect", True)
        self.opening_detect_radius = rospy.get_param("~opening_detect_radius", 0.30)
        self.opening_ring_width = rospy.get_param("~opening_ring_width", 0.08)
        self.opening_min_clear_diff = int(rospy.get_param("~opening_min_clear_diff", 3))
        self.opening_best_bonus = rospy.get_param("~opening_best_bonus", 45.0)
        self.opening_not_best_penalty = rospy.get_param("~opening_not_best_penalty", 22.0)
        self.opening_count_weight = rospy.get_param("~opening_count_weight", 10.0)
        self.opening_unknown_penalty = rospy.get_param("~opening_unknown_penalty", 0.0)

        self.path_corridor_width = rospy.get_param("~path_corridor_width", 0.36)
        self.path_corridor_min_points = int(rospy.get_param("~path_corridor_min_points", 4))
        self.path_corridor_ignore_near_start = rospy.get_param("~path_corridor_ignore_near_start", 0.06)
        self.path_corridor_ignore_near_goal = rospy.get_param("~path_corridor_ignore_near_goal", 0.08)

        self.corridor_width = rospy.get_param("~corridor_width", 0.32)
        self.corridor_min_points = int(rospy.get_param("~corridor_min_points", 8))

        self.scan_memory_time = rospy.get_param("~scan_memory_time", 0.4)
        self.recognition_max_range = rospy.get_param("~recognition_max_range", 1.2)
        self.max_entries_to_try = int(rospy.get_param("~max_entries_to_try", 3))
        self.scan_memory = []

        # 点云采集降频缓存
        self.scan_collect_min_interval = rospy.get_param("~scan_collect_min_interval", 0.25)
        self.scan_collect_stride = max(1, int(rospy.get_param("~scan_collect_stride", 3)))
        self._last_collect_time = rospy.Time(0)
        self._last_collect_points = []
        self._last_scan_stamp = None
        self._last_tf_stamp = None

        # 入口评分缓存
        self.entry_score_cache_time = rospy.get_param("~entry_score_cache_time", 0.45)
        self.entry_score_cache_pose_dist = rospy.get_param("~entry_score_cache_pose_dist", 0.08)
        self.entry_score_cache_yaw = rospy.get_param("~entry_score_cache_yaw", 0.12)
        self._entry_score_cache = None

        self.obstacle_park_accept_dist = rospy.get_param("~obstacle_park_accept_dist", 0.16)
        self.obstacle_park_front_min = rospy.get_param("~obstacle_park_front_min", 0.17)
        # obstacle_park_front_max 必须 > enter_relaxed_front_stop_dist
        self.obstacle_park_front_max = rospy.get_param("~obstacle_park_front_max", 0.45)
        self.obstacle_park_yaw_tolerance = rospy.get_param("~obstacle_park_yaw_tolerance", 0.10)
        self.obstacle_park_enter_travel_min = rospy.get_param("~obstacle_park_enter_travel_min", 0.30)

        self.park_deep_offset = rospy.get_param("~park_deep_offset", 0.20)

        # 近距离直接入库 (九宫格间距0.4m=entry_offset, 入口与邻目标重叠)
        self.close_range_direct_dist = rospy.get_param("~close_range_direct_dist", 0.8)

        # OCR后手动退出
        self.exit_after_success = rospy.get_param("~exit_after_success", False)
        self.exit_distance = rospy.get_param("~exit_distance", 0.24)
        self.exit_speed = rospy.get_param("~exit_speed", 0.090)
        self.last_successful_entry = None

        self.yaw_tolerance = rospy.get_param("~yaw_tolerance", 0.09)
        self.align_timeout = rospy.get_param("~align_timeout", 10.0)
        self.kp_yaw = rospy.get_param("~kp_yaw", 2.50)
        self.kd_yaw = rospy.get_param("~kd_yaw", 0.0)
        self.max_align_wz = rospy.get_param("~max_align_wz", 0.90)
        self.max_enter_wz = rospy.get_param("~max_enter_wz", 0.12)
        self.kp_enter_yaw = rospy.get_param("~kp_enter_yaw", self.kp_yaw)
        self.align_accept_yaw_error = rospy.get_param("~align_accept_yaw_error", 0.30)

        self.nav_timeout = rospy.get_param("~nav_timeout", 30.0)
        self.entry_reached_tolerance = rospy.get_param("~entry_reached_tolerance", 0.18)

        self.direct_entry_timeout = rospy.get_param("~direct_entry_timeout", 8.0)
        self.direct_entry_kp = rospy.get_param("~direct_entry_kp", 1.0)
        self.direct_entry_max_v = rospy.get_param("~direct_entry_max_v", 0.12)
        self.direct_entry_tolerance = rospy.get_param("~direct_entry_tolerance", 0.10)
        self.direct_entry_start_max_dist = rospy.get_param("~direct_entry_start_max_dist", 1.45)
        # 阻塞计数从3改5
        self.direct_block_max_count = max(5, int(rospy.get_param("~direct_block_max_count", 5)))
        self.direct_no_progress_max_count = max(45, int(rospy.get_param("~direct_no_progress_max_count", 45)))
        # 直驱分段限速
        self.direct_entry_slow_dist = rospy.get_param("~direct_entry_slow_dist", 0.55)
        self.direct_entry_precise_dist = rospy.get_param("~direct_entry_precise_dist", 0.26)
        self.direct_entry_slow_v = rospy.get_param("~direct_entry_slow_v", 0.070)
        self.direct_entry_precise_v = rospy.get_param("~direct_entry_precise_v", 0.035)
        # 直驱柔性阻塞观察期
        self.direct_entry_allow_soft_block_time = rospy.get_param("~direct_entry_allow_soft_block_time", 0.45)

        self.backoff_time = rospy.get_param("~backoff_time", 0.7)
        self.backoff_speed = rospy.get_param("~backoff_speed", 0.085)
        # 可选关闭后退脱困
        self.enable_backoff_escape = rospy.get_param("~enable_backoff_escape", True)

        self.enter_timeout = rospy.get_param("~enter_timeout", 15.0)
        self.kp_enter = rospy.get_param("~kp_enter", 1.12)
        self.max_enter_v = rospy.get_param("~max_enter_v", 0.120)
        self.slow_dist = rospy.get_param("~slow_dist", 0.13)
        self.precise_dist = rospy.get_param("~precise_dist", 0.06)
        self.slow_v = rospy.get_param("~slow_v", 0.070)
        self.precise_v = rospy.get_param("~precise_v", 0.028)
        self.min_v = rospy.get_param("~min_v", 0.004)

        self.scan_topic = rospy.get_param("~scan_topic", "/scan_filtered")

        self.front_stop_dist = rospy.get_param("~front_stop_dist", 0.35)
        self.front_slow_dist = rospy.get_param("~front_slow_dist", 0.30)
        self.front_slow_v = rospy.get_param("~front_slow_v", 0.034)
        # ★ 倒车专用安全距离（后向避障用）
        self.reverse_stop_dist = rospy.get_param("~reverse_stop_dist", 0.22)
        self.reverse_slow_dist = rospy.get_param("~reverse_slow_dist", 0.17)
        self.reverse_slow_v = rospy.get_param("~reverse_slow_v", 0.055)
        self.side_stop_dist = rospy.get_param("~side_stop_dist", 0.21)
        self.any_stop_dist = rospy.get_param("~any_stop_dist", 0.085)
        # 入库末端放宽安全距离
        self.enter_relaxed_front_stop_dist = rospy.get_param("~enter_relaxed_front_stop_dist", 0.26)
        self.enter_relaxed_side_stop_dist = rospy.get_param("~enter_relaxed_side_stop_dist", 0.16)
        self.enter_relaxed_any_stop_dist = rospy.get_param("~enter_relaxed_any_stop_dist", 0.070)
        # 阻塞计数从2改4
        self.max_block_count = max(4, int(rospy.get_param("~max_block_count", 4)))

        self.last_block_front = False
        self.last_block_left = False
        self.last_block_right = False
        self.last_block_any = False
        self.last_yaw_err = 0.0

        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")

        self.enable_cmd_smoothing = rospy.get_param("~enable_cmd_smoothing", True)
        self.max_acc_x = rospy.get_param("~max_acc_x", 0.90)
        self.max_acc_y = rospy.get_param("~max_acc_y", 0.90)
        self.max_acc_wz = rospy.get_param("~max_acc_wz", 2.20)

        self.last_cmd = Twist()
        self.last_cmd_time = rospy.Time.now()
        self.latest_scan = None
        self.scan_sub = rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb, queue_size=1)
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)
        self.tf_listener = tf.TransformListener()
        self.preset_entry_map = {9: ["right", "up", "down"], 12: ["up", "right", "left"]}
        rospy.loginfo("导航节点已初始化，输入1唤醒语音识别")

    # =========================================================
    # 比赛编排方法
    # =========================================================
    def _wait_imu_ready(self, timeout=30.0, stable_time=3.0):
        rospy.loginfo("正在等待 IMU 数据就绪...")
        try:
            imu_msg = rospy.wait_for_message('/imu/data', Imu, timeout=timeout)
            cov0 = imu_msg.orientation_covariance[0]
            rospy.loginfo("IMU 首条数据已到达, 协方差[0]=%.6f", cov0)
            if cov0 < 0.01:
                rospy.sleep(stable_time)
            else:
                rospy.sleep(stable_time + 2.0)
            return True
        except rospy.ROSException:
            rospy.logwarn("IMU 数据超时, 无IMU保障继续比赛")
            return False

    def publish_audio(self):
        for _ in range(2):
            self.wakeup_pub.publish("wakeup")
            rospy.loginfo("已发送语音识别唤醒指令...")
            rospy.Rate(1).sleep()

    def voice_callback(self, msg):
        if self.start_flag:
            return
        text = msg.data.strip()
        if text == "开始":
            rospy.loginfo("检测到开始信号")
            self.start_flag = True

    def play_audio(self, audio_path):
        try:
            os.system('mplayer -ao alsa -nolirc -really-quiet %s > /dev/null 2>&1' % audio_path)
        except Exception as e:
            rospy.logerr("音频播放失败: %s", str(e))

    def tts_client(self, text):
        rospy.wait_for_service('tts_service')
        try:
            self.tts_service(StringServiceRequest(text))
        except rospy.ServiceException as e:
            rospy.logerr("TTS Client call failed: %s", str(e))

    def llm_client(self, query):
        rospy.wait_for_service('llm_query')
        try:
            return self.llm_query(query).result
        except rospy.ServiceException as e:
            rospy.logerr("LLM Service call failed: %s", e)
            return ""

    def call_ocr_detection_service(self):
        rospy.wait_for_service('/ocr_detection')
        try:
            resp = self.ocr_detection_service(TriggerRequest())
            return resp.message or ""
        except rospy.ServiceException as e:
            rospy.logerr("OCR服务调用失败: %s", e)
            return ""

    def set_pose(self, x=None, y=None, yaw=None):
        if x is None:
            x = rospy.get_param('~initial_pose_x', 0.0)
        if y is None:
            y = rospy.get_param('~initial_pose_y', 0.0)
        if yaw is None:
            yaw = rospy.get_param('~initial_pose_yaw', 0.0)
        init_cov = rospy.get_param('~initial_pose_cov', 0.01)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        q = transformations.quaternion_from_euler(0.0, 0.0, yaw / 180.0 * pi)
        pose.pose.pose.orientation.x = q[0]
        pose.pose.pose.orientation.y = q[1]
        pose.pose.pose.orientation.z = q[2]
        pose.pose.pose.orientation.w = q[3]
        pose.pose.covariance = [
            init_cov, 0, 0, 0, 0, 0,
            0, init_cov, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0,
            0, 0, 0, init_cov, 0, 0,
            0, 0, 0, 0, init_cov, 0,
            0, 0, 0, 0, 0, init_cov
        ]
        for _ in range(3):
            self.set_pose_pub.publish(pose)
            rospy.sleep(0.1)
        rospy.sleep(0.5)

    def _done_cb(self, status, result):
        self.arrive_pub.publish("arrived to target point")

    def _active_cb(self):
        pass

    def _feedback_cb(self, feedback):
        pass

    def cancel(self):
        self.move_base.cancel_all_goals()
        return True

    # =========================================================
    # 统一导航入口
    # =========================================================

    def is_target_area_open_fast(self, min_clearance=0.5):
        """快速扇区判断（无需点云变换）。
        直接在激光雷达坐标系下检查目标周围4个方向是否开阔。
        必须在机器人已到达目标附近时调用才有效。
        """
        pose = self.lookup_robot_pose()
        if pose is None or self.latest_scan is None:
            return False
        _, _, ryaw = pose
        # ROS标准坐标系: x东 y北 → up(北)=pi/2, right(东)=0, down(南)=-pi/2, left(西)=pi
        map_dirs = {"up": pi/2, "left": pi, "down": -pi/2, "right": 0.0}
        for map_angle in map_dirs.values():
            # 地图朝向 → 机器人基座坐标系角度
            base_angle = normalize_angle(map_angle - ryaw)
            deg = math.degrees(base_angle)
            if self.get_sector_min_range(deg - 25, deg + 25) < min_clearance:
                return False
        return True

    def park_at_point(self, x, y, yaw_deg, enable_precise=True):
        self.target_x = x
        self.target_y = y
        self.target_yaw_deg = yaw_deg
        self.target_yaw = math.radians(yaw_deg)

        if not enable_precise:
            rospy.loginfo("[Park] 快速模式: x=%.3f y=%.3f yaw=%.1f", x, y, yaw_deg)
            return self._goto_simple(x, y, yaw_deg)

        rospy.loginfo("[Park] 精停模式: x=%.3f y=%.3f yaw=%.1f", x, y, yaw_deg)

        # 远距离预导航
        cur_pose = self.lookup_robot_pose()
        if cur_pose is not None:
            dist_to_target = math.hypot(x - cur_pose[0], y - cur_pose[1])
            if dist_to_target > 2.0:
                rospy.loginfo("[Park] 距离目标 %.2fm，先导航到附近", dist_to_target)
                self._goto_simple(x, y, yaw_deg)

        # ★ 近距离直接入库：跳过入口检测
        # 九宫格间距0.4m=entry_offset，入口点与邻目标重叠，扫描分析会把邻盒墙壁当障碍
        cur_pose = self.lookup_robot_pose()
        if cur_pose is not None:
            dist_to_target = math.hypot(x - cur_pose[0], y - cur_pose[1])
            if dist_to_target < self.close_range_direct_dist and dist_to_target > 0.03:
                rospy.loginfo("[Park] 近距离(%.2fm)，直接入库", dist_to_target)
                ok = self.close_range_direct_entry()
                if ok:
                    rospy.loginfo("[Park] SUCCESS: close range direct")
                    self.stop_robot()
                    self.last_successful_entry = self._make_synthetic_entry()
                    return True
                rospy.logwarn("[Park] 近距离入库失败，fallback 正常流程")
                self.stop_robot()

        # --- 快速扇区判断（轻量，无点云变换） ---
        if self.enable_direct_center and self.is_target_area_open_fast(0.5):
            rospy.loginfo("[Park] 快速扇区判定为开阔 -> 直接导航")
            ok = self.try_direct_goal_center()
            if ok:
                self.stop_robot()
                return True
            # 直接导航失败时检查位置
            pose = self.lookup_robot_pose()
            if pose is not None and math.hypot(x - pose[0], y - pose[1]) < self.xy_tolerance * 2.0:
                rospy.loginfo("[Park] 已接近目标，对准朝向")
                self.align_to_yaw(self.target_yaw)
                self.stop_robot()
                return True
            rospy.logwarn("[Park] 直接导航失败，fallback 点云判断")
            self.stop_robot()

        # 判断是否开阔: 点云判断（fallback）
        points = self.collect_scan_points_in_map()
        is_open = False

        if len(points) < self.side_detect_min_points:
            rospy.loginfo("[Park] 点云不足(%d点)，判定为开阔", len(points))
            is_open = True
        else:
            sides = self.evaluate_target_sides(points)
            blocked_count = len([k for k, v in sides.items() if v["blocked"]])
            if blocked_count == 0:
                rospy.loginfo("[Park] 四面无障碍，完全开阔")
                is_open = True
            elif blocked_count == 1:
                rospy.loginfo("[Park] 仅1面有障碍(可能是远墙)，判定为开阔")
                is_open = True
            else:
                rospy.loginfo("[Park] %d面有障碍，非开阔", blocked_count)
                is_open = False

        if is_open:
            rospy.loginfo("[Park] 目标区域开阔 -> 直接导航")
            ok = self.try_direct_goal_center()
            if ok:
                rospy.loginfo("[Park] SUCCESS: direct center")
                self.stop_robot()
                return True
            pose = self.lookup_robot_pose()
            if pose is not None:
                dist_now = math.hypot(x - pose[0], y - pose[1])
                if dist_now < self.xy_tolerance * 2.0:
                    rospy.loginfo("[Park] 已接近目标(%.3fm)，直接对准朝向", dist_now)
                    self.align_to_yaw(self.target_yaw)
                    self.stop_robot()
                    return True
            rospy.logwarn("[Park] 直接导航失败，fallback 入口模式")
            self.stop_robot()

        rospy.loginfo("[Park] 入口模式")
        entries = self.generate_entries()

        if hasattr(self, 'current_goal_index') and self.current_goal_index in self.preset_entry_map:
            preferred = self.preset_entry_map[self.current_goal_index]
            priority = {name: i for i, name in enumerate(preferred)}
            entries.sort(key=lambda e: priority.get(e["name"], len(preferred)))
        elif self.enable_entry_recognition:
            entries = self.sort_entries_by_obstacle_score(entries)
        else:
            entries = self.sort_entries_by_robot_position(entries)

        if self.max_entries_to_try > 0 and self.max_entries_to_try < len(entries):
            entries = entries[:self.max_entries_to_try]

        rospy.loginfo("[Park] Entry order: %s", ",".join([e["name"] for e in entries]))

        for i, entry in enumerate(entries):
            rospy.loginfo("[Park] Try %d/%d: %s", i+1, len(entries), entry["name"])
            ok = self.goto_entry(entry)
            if not ok:
                self.stop_robot()
                rospy.sleep(0.2)
                continue

            self.move_base.cancel_all_goals()
            rospy.sleep(0.2)
            self.stop_robot()

            align_ok = self.align_to_yaw(entry["target_yaw"])
            if not align_ok:
                yaw_err_now = self.get_yaw_error(entry["target_yaw"])
                if yaw_err_now is not None and abs(yaw_err_now) < self.align_accept_yaw_error:
                    rospy.logwarn("[Park] Yaw align acceptable (err=%.3f)", yaw_err_now)
                else:
                    self.stop_robot()
                    rospy.sleep(0.2)
                    continue

            enter_ok = self.enter_to_target_box(entry)
            if enter_ok:
                rospy.loginfo("[Park] SUCCESS: parked by entry %s", entry["name"])
                self.stop_robot()
                rospy.sleep(0.3)

                yaw_diff = abs(normalize_angle(self.target_yaw - entry["target_yaw"]))
                if yaw_diff > self.yaw_tolerance:
                    rospy.loginfo("[Park] Realign from entry yaw %.1f to target yaw %.1f",
                                  math.degrees(entry["target_yaw"]),
                                  math.degrees(self.target_yaw))
                    self.align_to_yaw(self.target_yaw)

                self.last_successful_entry = entry
                if self.exit_after_success:
                    rospy.loginfo("[Park] Auto exit from target box")
                    self.exit_from_entry(entry)
                    self.stop_robot()
                return True

            rospy.logwarn("[Park] Entry %s failed", entry["name"])
            self.stop_robot()
            rospy.sleep(0.3)

        rospy.logerr("[Park] FAILED: all entries failed")
        self.stop_robot()

        # ★★ 强制直接导航兜底：入口模式全部失败时，直接导航到目标
        rospy.logwarn("[Park] 所有入口失败，强制直接导航兜底")
        ok = self._goto_simple(x, y, yaw_deg)
        if ok:
            rospy.loginfo("[Park] SUCCESS: forced goto_simple (fallback)")
            return True
        pose = self.lookup_robot_pose()
        if pose is not None and math.hypot(x - pose[0], y - pose[1]) < self.xy_tolerance * 2.0:
            rospy.loginfo("[Park] 兜底后已接近目标，对准朝向")
            self.align_to_yaw(self.target_yaw)
            self.stop_robot()
            return True
        rospy.logerr("[Park] 强制直接导航兜底也失败")
        self.stop_robot()
        return False

    def _goto_simple(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        q = yaw_to_quat(yaw)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal, self._done_cb, self._active_cb, self._feedback_cb)
        result = self.move_base.wait_for_result(rospy.Duration(120))
        if not result:
            self.move_base.cancel_goal()
            return False
        return self.move_base.get_state() == GoalStatus.SUCCEEDED

    # =========================================================
    # 精停方法
    # =========================================================
    def scan_cb(self, msg):
        self.latest_scan = msg

    def try_direct_goal_center(self):
        ok = self.send_move_base_pose(self.target_x, self.target_y, self.target_yaw, self.direct_center_timeout)
        if ok:
            return True
        if self.is_robot_near_point(self.target_x, self.target_y, self.direct_center_tolerance):
            self.move_base.cancel_all_goals()
            self.stop_robot()
            return True
        self.move_base.cancel_all_goals()
        self.stop_robot()
        return False

    def send_move_base_pose(self, x, y, yaw_rad, timeout):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.map_frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        q = yaw_to_quat(yaw_rad)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal)
        finished = self.move_base.wait_for_result(rospy.Duration(timeout))
        if not finished:
            self.move_base.cancel_goal()
            return False
        state = self.move_base.get_state()
        if state != GoalStatus.SUCCEEDED:
            self.move_base.cancel_goal()
            return False
        return True

    def generate_entries(self):
        tx = self.target_x
        ty = self.target_y
        d = self.entry_offset
        raw_entries = [
            {"name": "right", "entry_x": tx + d, "entry_y": ty, "axis_x": -1.0, "axis_y": 0.0, "target_yaw": math.pi},
            {"name": "left",  "entry_x": tx - d, "entry_y": ty, "axis_x": 1.0,  "axis_y": 0.0, "target_yaw": 0.0},
            {"name": "up",    "entry_x": tx, "entry_y": ty + d, "axis_x": 0.0, "axis_y": -1.0, "target_yaw": -math.pi / 2},
            {"name": "down",  "entry_x": tx, "entry_y": ty - d, "axis_x": 0.0, "axis_y": 1.0,  "target_yaw": math.pi / 2},
        ]
        entries = []
        for e in raw_entries:
            e["entry_yaw"] = math.atan2(ty - e["entry_y"], tx - e["entry_x"])
            entries.append(e)
        return entries

    def sort_entries_by_robot_position(self, entries):
        pose = self.lookup_robot_pose()
        if pose is None:
            return entries
        rx, ry, _ = pose
        return sorted(entries, key=lambda e: math.hypot(e["entry_x"] - rx, e["entry_y"] - ry))

    def count_points_in_path_corridor(self, points, start_x, start_y, goal_x, goal_y, width):
        dx = goal_x - start_x
        dy = goal_y - start_y
        length = math.sqrt(dx * dx + dy * dy)
        if length < 1e-4:
            return 0
        half_width = width * 0.5
        count = 0
        for mx, my in points:
            vx = mx - start_x
            vy = my - start_y
            along = (vx * dx + vy * dy) / length
            side = abs((-vx * dy + vy * dx) / length)
            if along <= self.path_corridor_ignore_near_start:
                continue
            if along >= length - self.path_corridor_ignore_near_goal:
                continue
            if 0.0 < along < length and side <= half_width:
                count += 1
        return count

    def is_current_path_to_target_blocked(self, points):
        pose = self.lookup_robot_pose()
        if pose is None:
            return False
        rx, ry, _ = pose
        count = self.count_points_in_path_corridor(
            points, rx, ry, self.target_x, self.target_y, self.current_path_width)
        return count >= self.current_path_min_points

    def detect_opening_by_circle(self, points):
        counts = {"left": 0, "right": 0, "up": 0, "down": 0}
        tx = self.target_x
        ty = self.target_y
        r_min = self.opening_detect_radius - self.opening_ring_width * 0.5
        r_max = self.opening_detect_radius + self.opening_ring_width * 0.5
        r_min_sq = r_min * r_min
        r_max_sq = r_max * r_max
        ring_count = 0
        for mx, my in points:
            dx = mx - tx
            dy = my - ty
            r_sq = dx * dx + dy * dy
            if r_sq < r_min_sq or r_sq > r_max_sq:
                continue
            ring_count += 1
            # 用角度区间比较取代math.degrees(math.atan2)，消除数学函数调用
            if dy >= -dx and dy <= dx:
                counts["right"] += 1       # -45~45 deg
            elif dy > dx and dy >= -dx:
                counts["up"] += 1          # 45~135 deg
            elif dy < -dx and dy < dx:
                counts["left"] += 1        # 135~180 / -180~-135
            else:
                counts["down"] += 1        # -135~-45 deg
        min_count = min(counts.values())
        max_count = max(counts.values())
        best_names = []
        confident = False
        if ring_count > 0 and (max_count - min_count) >= self.opening_min_clear_diff:
            confident = True
            thr = min_count + 1
            for k in ["left", "right", "up", "down"]:
                if counts[k] <= thr:
                    best_names.append(k)
        return {"counts": counts, "ring_count": ring_count, "best_names": best_names, "confident": confident}
    def sort_entries_by_obstacle_score(self, entries):
        now = rospy.Time.now()
        pose = self.lookup_robot_pose()
        if pose is None:
            return self.sort_entries_by_robot_position(entries)
        rx, ry, ryaw = pose

        if self._entry_score_cache is not None:
            cache_t, cache_pose, cache_entries = self._entry_score_cache
            crx, cry, cryaw = cache_pose
            age = (now - cache_t).to_sec()
            moved = math.hypot(rx - crx, ry - cry)
            yaw_changed = abs(normalize_angle(ryaw - cryaw))
            same_names = sorted([e["name"] for e in entries]) == sorted([e["name"] for e in cache_entries])
            if age <= self.entry_score_cache_time and moved <= self.entry_score_cache_pose_dist \
                    and yaw_changed <= self.entry_score_cache_yaw and same_names:
                return [dict(e) for e in cache_entries]

        points = self.collect_scan_points_in_map()
        sides = self.evaluate_target_sides(points)
        opening = {"counts": {"left": 0, "right": 0, "up": 0, "down": 0},
                   "ring_count": 0, "best_names": [], "confident": False}
        if self.enable_opening_circle_detect:
            opening = self.detect_opening_by_circle(points)

        open_names = [k for k in ["left", "right", "up", "down"] if not sides[k]["blocked"]]

        for e in entries:
            dist = math.hypot(e["entry_x"] - rx, e["entry_y"] - ry)
            side_blocked = sides.get(e["name"], {"blocked": False})["blocked"]
            side_count = sides.get(e["name"], {"count": 0})["count"]
            old_corridor_count = self.count_corridor_points(points, e)
            path_count = self.count_points_in_path_corridor(
                points, e["entry_x"], e["entry_y"], self.target_x, self.target_y, self.path_corridor_width)
            opening_count = opening["counts"].get(e["name"], 0)
            is_best_opening = e["name"] in opening["best_names"]

            score = dist * 1.0
            if self.enable_opening_circle_detect:
                score += opening_count * self.opening_count_weight
                if opening["confident"]:
                    if is_best_opening:
                        score -= self.opening_best_bonus
                    else:
                        score += self.opening_not_best_penalty
                else:
                    score += self.opening_unknown_penalty
            if path_count >= self.path_corridor_min_points:
                score += 35.0 + path_count * 4.0
            else:
                score -= 10.0
            if side_blocked:
                score += 18.0 + side_count * 1.5
            if old_corridor_count >= self.corridor_min_points:
                score += 8.0 + old_corridor_count * 1.0
            if (not side_blocked) and len(open_names) <= 2:
                score -= 5.0

            e["score"] = score
            e["path_count"] = path_count
            e["side_blocked"] = side_blocked
            e["opening_count"] = opening_count
            e["is_best_opening"] = is_best_opening

        sorted_entries = sorted(entries, key=lambda x: x.get("score", 999.0))
        self._entry_score_cache = (now, (rx, ry, ryaw), [dict(e) for e in sorted_entries])
        return sorted_entries

    def collect_scan_points_in_map(self):
        now = rospy.Time.now()
        if self.latest_scan is None:
            return []
        scan = self.latest_scan
        scan_stamp = scan.header.stamp
        age = (now - self._last_collect_time).to_sec()
        if self._last_collect_points and age >= 0.0 and age < self.scan_collect_min_interval:
            return list(self._last_collect_points)
        if self._last_scan_stamp == scan_stamp and self._last_collect_points:
            return list(self._last_collect_points)

        points = []
        try:
            self.tf_listener.waitForTransform(
                self.map_frame, scan.header.frame_id, rospy.Time(0), rospy.Duration(0.2))
            trans, rot = self.tf_listener.lookupTransform(
                self.map_frame, scan.header.frame_id, rospy.Time(0))
            # ★ 检查TF时间戳新鲜度，丢弃陈旧变换的点云
            tf_stamp = rospy.Time.now()
            if self._last_tf_stamp is not None:
                tf_age = (tf_stamp - self._last_tf_stamp).to_sec()
                if tf_age > 1.0:
                    rospy.logwarn_throttle(2.0, "TF age %.2fs > 1s, clearing scan memory", tf_age)
                    self.scan_memory = []
            self._last_tf_stamp = tf_stamp
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            cos_yaw = math.cos(yaw)
            sin_yaw = math.sin(yaw)
            stride = self.scan_collect_stride
            for i in range(0, len(scan.ranges), stride):
                r = scan.ranges[i]
                if math.isnan(r) or math.isinf(r):
                    continue
                if r <= scan.range_min or r >= scan.range_max:
                    continue
                a = scan.angle_min + i * scan.angle_increment
                lx = r * math.cos(a)
                ly = r * math.sin(a)
                mx = trans[0] + cos_yaw * lx - sin_yaw * ly
                my = trans[1] + sin_yaw * lx + cos_yaw * ly
                if math.hypot(mx - self.target_x, my - self.target_y) <= self.recognition_max_range:
                    points.append((mx, my))
            self.scan_memory.append((now, points))
        except Exception as e:
            rospy.logwarn_throttle(1.0, "collect_scan_points_in_map failed: %s", str(e))

        new_memory = []
        combined = []
        for t, ps in self.scan_memory:
            if (now - t).to_sec() <= self.scan_memory_time:
                new_memory.append((t, ps))
                combined.extend(ps)
        self.scan_memory = new_memory
        self._last_collect_time = now
        self._last_collect_points = list(combined)
        self._last_scan_stamp = scan_stamp
        return combined

    def evaluate_target_sides(self, points):
        tx, ty = self.target_x, self.target_y
        h = self.target_box_half_size
        w = self.side_detect_width * 0.5
        # 预先计算边界，避免循环中重复计算
        lx_min = tx - h - w; lx_max = tx - h + w
        rx_min = tx + h - w; rx_max = tx + h + w
        dy_min = ty - h;     dy_max = ty + h
        dx_min = tx - h;     dx_max = tx + h
        uy_min = ty + h - w; uy_max = ty + h + w
        dy2_min = ty - h - w; dy2_max = ty - h + w
        counts = {"left": 0, "right": 0, "up": 0, "down": 0}
        for mx, my in points:
            # 先判断y范围，再判断左右侧
            if dy_min <= my <= dy_max:
                if lx_min <= mx <= lx_max:
                    counts["left"] += 1
                    continue
                if rx_min <= mx <= rx_max:
                    counts["right"] += 1
                    continue
            # 再判断x范围，再判断上下侧
            if dx_min <= mx <= dx_max:
                if dy2_min <= my <= dy2_max:
                    counts["down"] += 1
                    continue
                if uy_min <= my <= uy_max:
                    counts["up"] += 1
                    continue
        return {k: {"count": counts[k], "blocked": counts[k] >= self.side_detect_min_points}
                for k in ["left", "right", "up", "down"]}

    def is_target_area_open(self, points):
        sides = self.evaluate_target_sides(points)
        return len([k for k, v in sides.items() if v["blocked"]]) == 0

    def count_corridor_points(self, points, entry):
        tx, ty = self.target_x, self.target_y
        ex, ey = entry["entry_x"], entry["entry_y"]
        half_w = self.corridor_width * 0.5
        count = 0
        if entry["name"] in ["left", "right"]:
            for mx, my in points:
                if min(ex, tx) <= mx <= max(ex, tx) and (ty - half_w) <= my <= (ty + half_w):
                    count += 1
        else:
            for mx, my in points:
                if (tx - half_w) <= mx <= (tx + half_w) and min(ey, ty) <= my <= max(ey, ty):
                    count += 1
        return count

    def goto_entry(self, entry):
        x, y, yaw = entry["entry_x"], entry["entry_y"], entry["entry_yaw"]
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.map_frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        q = yaw_to_quat(yaw)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal)
        finished = self.move_base.wait_for_result(rospy.Duration(self.nav_timeout))
        if finished and self.move_base.get_state() == GoalStatus.SUCCEEDED:
            return True
        self.move_base.cancel_goal()
        self.stop_robot()
        if self.is_robot_near_point(x, y, self.entry_reached_tolerance):
            return True
        dist = self.distance_to_point(x, y)
        if dist is None or dist > self.direct_entry_start_max_dist:
            return False
        return self.direct_drive_to_entry(x, y)

    def direct_drive_to_entry(self, x, y):
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        block_count = 0
        soft_block_start = None
        last_dist = None
        no_progress_count = 0

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.publish_soft_stop()
                rate.sleep()
                continue

            rx, ry, ryaw = pose
            ex_map, ey_map = x - rx, y - ry
            dist = math.hypot(ex_map, ey_map)
            elapsed = (rospy.Time.now() - start_time).to_sec()

            if dist < self.direct_entry_tolerance:
                self.stop_robot(gentle=True)
                return True

            if elapsed > self.direct_entry_timeout:
                self.stop_robot(gentle=True)
                return dist < self.direct_entry_tolerance * 1.4

            if dist > self.direct_entry_start_max_dist + 0.25:
                self.stop_robot(gentle=True)
                return False

            # 分段限速
            max_v = self.direct_entry_max_v
            if dist < self.direct_entry_precise_dist:
                max_v = min(max_v, self.direct_entry_precise_v)
            elif dist < self.direct_entry_slow_dist:
                max_v = min(max_v, self.direct_entry_slow_v)

            vx_map = self.direct_entry_kp * ex_map
            vy_map = self.direct_entry_kp * ey_map
            speed = math.hypot(vx_map, vy_map)
            if speed > max_v:
                scale = max_v / max(1e-5, speed)
                vx_map *= scale
                vy_map *= scale

            cmd_raw = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)
            cmd_raw.angular.z = 0.0
            cmd = self.apply_laser_safety(cmd_raw)

            # ★ 横向主动避障：直驱时前方阻塞尝试侧向绕行
            if (self.last_block_front or self.last_block_any) and dist > 0.15:
                left_clear = self.get_sector_min_range(55, 125)
                right_clear = self.get_sector_min_range(-125, -55)
                if right_clear > self.side_stop_dist * 1.8:
                    cmd.linear.y = self.direct_entry_slow_v * 0.6
                    self.last_block_front = False
                    self.last_block_any = False
                elif left_clear > self.side_stop_dist * 1.8:
                    cmd.linear.y = -self.direct_entry_slow_v * 0.6
                    self.last_block_front = False
                    self.last_block_any = False

            blocked_now = (abs(cmd.linear.x) < 1e-4 and abs(cmd.linear.y) < 1e-4
                          and (self.last_block_front or self.last_block_left
                               or self.last_block_right or self.last_block_any))

            if blocked_now:
                block_count += 1
                if soft_block_start is None:
                    soft_block_start = rospy.Time.now()
                soft_time = (rospy.Time.now() - soft_block_start).to_sec()
                self.publish_soft_stop()
                if block_count >= self.direct_block_max_count \
                        and soft_time >= self.direct_entry_allow_soft_block_time:
                    if self.enable_backoff_escape:
                        self.backoff_from_obstacle()
                    else:
                        self.stop_robot(gentle=True)
                    return False
                rate.sleep()
                continue
            else:
                block_count = 0
                soft_block_start = None

            if elapsed > 2.5 and last_dist is not None:
                if abs(last_dist - dist) < 0.002:
                    no_progress_count += 1
                else:
                    no_progress_count = 0
                if no_progress_count >= self.direct_no_progress_max_count:
                    if self.enable_backoff_escape:
                        self.backoff_from_obstacle()
                    else:
                        self.stop_robot(gentle=True)
                    return False

            last_dist = dist
            self.publish_cmd(cmd)
            rate.sleep()
        return False

    def backoff_from_obstacle(self):
        """目标感知倒退：根据目标方向计算倒退向量，而非固定x/y方向。
        在九宫格/盒子场景中，机器人根据目标方位选择合适的逃逸方向。
        """
        rospy.logwarn("Escape: front=%s left=%s right=%s any=%s",
                      self.last_block_front, self.last_block_left,
                      self.last_block_right, self.last_block_any)

        pose = self.lookup_robot_pose()
        if pose is None:
            cmd = Twist()
            cmd.linear.x = -abs(self.backoff_speed)
            cmd.angular.z = 0.0
        else:
            rx, ry, ryaw = pose
            # 计算远离目标的方向（逆目标方向 = 倒退方向）
            ex = rx - self.target_x
            ey = ry - self.target_y
            dist_to_target = math.hypot(ex, ey)
            if dist_to_target > 0.05:
                vx_map = (ex / dist_to_target) * abs(self.backoff_speed)
                vy_map = (ey / dist_to_target) * abs(self.backoff_speed)
            else:
                # 目标太近，直接沿机器人后方倒退
                vx_map = -math.cos(ryaw) * abs(self.backoff_speed)
                vy_map = -math.sin(ryaw) * abs(self.backoff_speed)

            # 如果某一侧被阻塞，添加远离该侧的分量
            if self.last_block_left and not self.last_block_right:
                vy_map += abs(self.backoff_speed) * 0.4
            elif self.last_block_right and not self.last_block_left:
                vy_map -= abs(self.backoff_speed) * 0.4

            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)

        cmd.angular.z = 0.0
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            if (rospy.Time.now() - start_time).to_sec() > self.backoff_time:
                break
            # 倒退过程中持续检查后方安全距离
            rear = min(self.get_sector_min_range(160, 180), self.get_sector_min_range(-180, -160))
            if rear < self.reverse_stop_dist:
                break
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot()
        rospy.sleep(0.2)
    def backoff_from_obstacle(self):
        rospy.logwarn("Escape: front=%s left=%s right=%s any=%s",
                      self.last_block_front, self.last_block_left,
                      self.last_block_right, self.last_block_any)
        cmd = Twist()
        if self.last_block_front or self.last_block_any:
            cmd.linear.x = -abs(self.backoff_speed)
        if self.last_block_right:
            cmd.linear.y = abs(self.backoff_speed)
        if self.last_block_left:
            cmd.linear.y = -abs(self.backoff_speed)
        if abs(cmd.linear.x) < 1e-5 and abs(cmd.linear.y) < 1e-5:
            cmd.linear.x = -abs(self.backoff_speed)
        cmd.angular.z = 0.0

        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            if (rospy.Time.now() - start_time).to_sec() > self.backoff_time:
                break
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot()
        rospy.sleep(0.2)

    def align_to_yaw(self, target_yaw):
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        stable_count = 0
        self.last_yaw_err = 0.0

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.stop_robot()
                rate.sleep()
                continue
            _, _, yaw = pose
            err = normalize_angle(target_yaw - yaw)
            d_err = err - self.last_yaw_err
            self.last_yaw_err = err

            elapsed = (rospy.Time.now() - start_time).to_sec()
            if elapsed > self.align_timeout:
                self.stop_robot()
                return abs(err) < self.align_accept_yaw_error

            if abs(err) < self.yaw_tolerance:
                stable_count += 1
                self.stop_robot()
                if stable_count >= 6:
                    return True
                rate.sleep()
                continue

            stable_count = 0
            cmd = Twist()
            cmd.angular.z = self.clamp(
                self.kp_yaw * err + self.kd_yaw * d_err,
                -self.max_align_wz, self.max_align_wz)
            if abs(cmd.angular.z) < 0.015:
                cmd.angular.z = 0.0
            self.publish_cmd(cmd)
            rate.sleep()
        return False

    def get_yaw_error(self, target_yaw):
        pose = self.lookup_robot_pose()
        if pose is None:
            return None
        return normalize_angle(target_yaw - pose[2])

    def is_obstacle_parking_good_enough(self, dist, yaw_err, enter_travel=0.0):
        front = self.get_sector_min_range(-15, 15)
        left_front = self.get_sector_min_range(15, 55)
        right_front = self.get_sector_min_range(-55, -15)
        front_danger = min(front, left_front, right_front)

        yaw_ok = abs(yaw_err) <= self.obstacle_park_yaw_tolerance
        front_ok = self.obstacle_park_front_min <= front_danger <= self.obstacle_park_front_max

        if dist <= self.obstacle_park_accept_dist and yaw_ok and front_ok:
            return True
        if enter_travel >= self.obstacle_park_enter_travel_min and yaw_ok and front_ok:
            return True
        return False

    def close_range_direct_entry(self):
        """近距离直接入库：跳过入口检测，PD控制直驶目标。
        适用于九宫格等密集点位，入口点与相邻目标重叠无法走入口模式。
        """
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        stable_count = 0
        self.last_yaw_err = 0.0
        timeout = rospy.get_param("~close_range_direct_timeout", 12.0)

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.publish_soft_stop()
                rate.sleep()
                continue

            rx, ry, ryaw = pose
            ex_map = self.target_x - rx
            ey_map = self.target_y - ry
            dist = math.hypot(ex_map, ey_map)
            yaw_err = normalize_angle(self.target_yaw - ryaw)
            d_err = yaw_err - self.last_yaw_err
            self.last_yaw_err = yaw_err

            elapsed = (rospy.Time.now() - start_time).to_sec()

            # 超时
            if elapsed > timeout:
                self.stop_robot(gentle=True)
                return dist < self.xy_tolerance * 2.0 and abs(yaw_err) < self.yaw_tolerance * 2.0

            # 位置达标
            if dist < self.xy_tolerance and abs(yaw_err) < self.yaw_tolerance:
                stable_count += 1
                self.publish_soft_stop()
                if stable_count >= 5:
                    self.stop_robot(gentle=True)
                    return True
                rate.sleep()
                continue

            # 障碍物停车(贴墙)
            enter_travel = math.hypot(ex_map, ey_map) # 近距离无法精确算travel, 用距离变化粗略代替
            if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel=0.35):
                stable_count += 1
                self.publish_soft_stop()
                if stable_count >= 5:
                    self.stop_robot(gentle=True)
                    return True
                rate.sleep()
                continue

            stable_count = 0

            # 三段限速
            max_v = self.max_enter_v
            if dist < self.precise_dist:
                max_v = min(max_v, self.precise_v)
            elif dist < self.slow_dist:
                max_v = min(max_v, self.slow_v)

            # P控制驱动：方向指向目标
            speed = self.clamp(self.kp_enter * dist, self.min_v, max_v)
            if dist > 0.01:
                vx_map = speed * ex_map / dist
                vy_map = speed * ey_map / dist
            else:
                vx_map = 0.0
                vy_map = 0.0

            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)

            # 偏航PD控制
            cmd.angular.z = self.clamp(
                self.kp_enter_yaw * yaw_err + self.kd_yaw * d_err,
                -self.max_enter_wz, self.max_enter_wz)
            if abs(cmd.angular.z) < 0.012:
                cmd.angular.z = 0.0

            # 安全限制：近距离最后阶段放宽，避免把L型挡板当障碍
            if dist < max(self.slow_dist, 0.15):
                cmd = self.apply_laser_safety_relaxed(cmd)
            else:
                cmd = self.apply_laser_safety(cmd)

            # ★ 横向主动避障：前方阻塞时尝试侧向绕行
            if (self.last_block_front or self.last_block_any) and dist > 0.12:
                left_clear = self.get_sector_min_range(55, 125)
                right_clear = self.get_sector_min_range(-125, -55)
                if right_clear > self.front_stop_dist * 1.2:
                    cmd.linear.y = self.slow_v * 0.5
                    self.last_block_front = False
                    self.last_block_any = False
                elif left_clear > self.front_stop_dist * 1.2:
                    cmd.linear.y = -self.slow_v * 0.5
                    self.last_block_front = False
                    self.last_block_any = False

            self.publish_cmd(cmd)
            rate.sleep()

        return False

    def _make_synthetic_entry(self):
        """生成合成入口，用于近距离入库后的退出。
        退出方向 = target_yaw的反方向
        """
        axis_x = math.cos(self.target_yaw)
        axis_y = math.sin(self.target_yaw)
        return {
            "name": "synthetic",
            "axis_x": axis_x,
            "axis_y": axis_y,
            "target_yaw": self.target_yaw,
            "entry_x": self.target_x - axis_x * self.entry_offset,
            "entry_y": self.target_y - axis_y * self.entry_offset,
        }

    def enter_to_target_box(self, entry):
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        stable_count = 0
        block_count = 0
        soft_block_start = None

        axis_x = entry["axis_x"]
        axis_y = entry["axis_y"]
        target_yaw = entry["target_yaw"]
        park_x = self.target_x + axis_x * self.park_deep_offset
        park_y = self.target_y + axis_y * self.park_deep_offset

        start_pose = self.lookup_robot_pose()
        enter_start_x = start_pose[0] if start_pose else None
        enter_start_y = start_pose[1] if start_pose else None

        self.last_yaw_err = 0.0

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.publish_soft_stop()
                rate.sleep()
                continue

            rx, ry, ryaw = pose
            ex_map = park_x - rx
            ey_map = park_y - ry
            dist = math.hypot(ex_map, ey_map)
            yaw_err = normalize_angle(target_yaw - ryaw)
            d_err = yaw_err - self.last_yaw_err
            self.last_yaw_err = yaw_err
            enter_travel = math.hypot(rx - enter_start_x, ry - enter_start_y) if enter_start_x else 0.0
            elapsed = (rospy.Time.now() - start_time).to_sec()

            # 超时
            if elapsed > self.enter_timeout:
                self.stop_robot(gentle=True)
                if dist < self.xy_tolerance * 1.5 and abs(yaw_err) < self.yaw_tolerance:
                    return True
                return self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel)

            # 位置达标
            if dist < self.xy_tolerance and abs(yaw_err) < self.yaw_tolerance:
                stable_count += 1
                self.publish_soft_stop()
                if stable_count >= 5:
                    self.stop_robot(gentle=True)
                    return True
                rate.sleep()
                continue

            # 障碍物停车
            if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel):
                stable_count += 1
                self.publish_soft_stop()
                if stable_count >= 5:
                    self.stop_robot(gentle=True)
                    return True
                rate.sleep()
                continue

            stable_count = 0

            # 走过头
            progress = ex_map * axis_x + ey_map * axis_y
            if progress <= 0.0 and dist < self.xy_tolerance * 1.5:
                self.stop_robot(gentle=True)
                return True

            # 三段变速
            max_v = self.max_enter_v
            if dist < self.precise_dist:
                max_v = min(max_v, self.precise_v)
            elif dist < self.slow_dist:
                max_v = min(max_v, self.slow_v)

            # ★ 支持倒退：当目标在后方(progress<0)时反向行驶
            if progress >= 0.0:
                speed = self.clamp(self.kp_enter * progress, self.min_v, max_v)
            else:
                # 后退时限制速度更小，避免撞到后方障碍
                reverse_max = min(max_v, self.reverse_slow_v)
                speed = -self.clamp(self.kp_enter * abs(progress), self.min_v, reverse_max)


            vx_map = axis_x * speed
            vy_map = axis_y * speed
            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)

            # PD控制偏航
            cmd.angular.z = self.clamp(
                self.kp_enter_yaw * yaw_err + self.kd_yaw * d_err,
                -self.max_enter_wz, self.max_enter_wz)
            if abs(cmd.angular.z) < 0.012:
                cmd.angular.z = 0.0

            # ★ 倒车时使用倒车专用安全距离
            if speed < 0 and dist > self.slow_dist * 2:
                old_rear = self.reverse_stop_dist
                self.reverse_stop_dist = min(self.reverse_stop_dist, self.enter_relaxed_front_stop_dist)
                cmd = self.apply_laser_safety(cmd)
                self.reverse_stop_dist = old_rear
            elif dist < max(self.slow_dist, 0.15):
                cmd = self.apply_laser_safety_relaxed(cmd)
            else:
                cmd = self.apply_laser_safety(cmd)
            if dist < max(self.slow_dist, 0.15):
                cmd = self.apply_laser_safety_relaxed(cmd)
            else:
                cmd = self.apply_laser_safety(cmd)

            # ★ 横向主动避障：前方阻塞时尝试侧向绕行
            if (self.last_block_front or self.last_block_any) and dist > 0.15:
                left_clear = self.get_sector_min_range(55, 125)
                right_clear = self.get_sector_min_range(-125, -55)
                left_widen = self.get_sector_min_range(30, 85)
                right_widen = self.get_sector_min_range(-85, -30)
                if right_clear > self.side_stop_dist * 2.0 and right_widen > self.front_stop_dist * 0.8:
                    cmd.linear.y = self.slow_v * 0.5
                    self.last_block_front = False
                    self.last_block_any = False
                elif left_clear > self.side_stop_dist * 2.0 and left_widen > self.front_stop_dist * 0.8:
                    cmd.linear.y = -self.slow_v * 0.5
                    self.last_block_front = False
                    self.last_block_any = False

            # 阻塞检测
            blocked_now = (abs(cmd.linear.x) < 1e-4 and abs(cmd.linear.y) < 1e-4)

            if self.last_block_front:
                if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel):
                    stable_count += 1
                    self.publish_soft_stop()
                    if stable_count >= 5:
                        self.stop_robot(gentle=True)
                        return True
                    rate.sleep()
                    continue
                if dist > 0.25:
                    blocked_now = True

            if blocked_now:
                block_count += 1
                if soft_block_start is None:
                    soft_block_start = rospy.Time.now()
                self.publish_soft_stop()
                soft_time = (rospy.Time.now() - soft_block_start).to_sec()

                if block_count >= self.max_block_count and soft_time >= 0.35:
                    if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel):
                        self.stop_robot(gentle=True)
                        return True
                    if self.enable_backoff_escape:
                        self.backoff_from_obstacle()
                    else:
                        self.stop_robot(gentle=True)
                    return False
                rate.sleep()
                continue
            else:
                block_count = 0
                soft_block_start = None

            self.publish_cmd(cmd)
            rate.sleep()
        return False

    def exit_from_entry(self, entry):
        axis_x = entry["axis_x"]
        axis_y = entry["axis_y"]
        start_pose = self.lookup_robot_pose()
        if start_pose is None:
            return False
        sx, sy, _ = start_pose
        rate = rospy.Rate(20)
        start_time = rospy.Time.now()
        max_time = max(4.0, self.exit_distance / max(0.01, self.exit_speed) + 4.0)

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.stop_robot()
                rate.sleep()
                continue
            rx, ry, ryaw = pose
            moved = math.hypot(rx - sx, ry - sy)
            if moved >= self.exit_distance:
                self.stop_robot()
                return True
            if (rospy.Time.now() - start_time).to_sec() > max_time:
                self.stop_robot()
                return False
            vx_map = -axis_x * self.exit_speed
            vy_map = -axis_y * self.exit_speed
            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)
            cmd.angular.z = 0.0
            cmd = self.apply_exit_laser_safety(cmd)
            self.publish_cmd(cmd)
            rate.sleep()
        return False

    def map_velocity_to_base_cmd(self, vx_map, vy_map, yaw):
        cmd = Twist()
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        cmd.linear.x = cos_yaw * vx_map + sin_yaw * vy_map
        cmd.linear.y = -sin_yaw * vx_map + cos_yaw * vy_map
        return cmd

    def smooth_cmd(self, cmd):
        if not self.enable_cmd_smoothing:
            return cmd
        now = rospy.Time.now()
        dt = (now - self.last_cmd_time).to_sec()
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05
        out = Twist()
        out.linear.x = self.limit_delta(cmd.linear.x, self.last_cmd.linear.x, self.max_acc_x * dt)
        out.linear.y = self.limit_delta(cmd.linear.y, self.last_cmd.linear.y, self.max_acc_y * dt)
        out.angular.z = self.limit_delta(cmd.angular.z, self.last_cmd.angular.z, self.max_acc_wz * dt)
        self.last_cmd = out
        self.last_cmd_time = now
        return out

    def publish_cmd(self, cmd):
        cmd = self.smooth_cmd(cmd)
        self.cmd_pub.publish(cmd)

    def publish_soft_stop(self):
        self.publish_cmd(Twist())

    def apply_laser_safety(self, cmd):
        front = self.get_sector_min_range(-15, 15)
        left_front = self.get_sector_min_range(15, 55)
        right_front = self.get_sector_min_range(-55, -15)
        left_side = self.get_sector_min_range(55, 125)
        right_side = self.get_sector_min_range(-125, -55)
        # ★ 增加后方扇区检测，用于倒车场景
        rear = min(self.get_sector_min_range(160, 180), self.get_sector_min_range(-180, -160))

        front_danger = min(front, left_front, right_front)
        left_danger = min(left_front, left_side)
        right_danger = min(right_front, right_side)
        nearest = min(front_danger, left_side, right_side)

        self.last_block_front = False
        self.last_block_left = False
        self.last_block_right = False
        self.last_block_any = False

        if nearest < self.any_stop_dist:
            self.last_block_any = True
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            return cmd

        # ★ 前进 / 后退 分别检查不同扇区
        if cmd.linear.x > 0.0:
            if front_danger < self.front_stop_dist:
                self.last_block_front = True
                cmd.linear.x = 0.0
            elif front_danger < self.front_slow_dist:
                cmd.linear.x = min(cmd.linear.x, self.front_slow_v)
        elif cmd.linear.x < 0.0:
            # 倒车时：检查后方，用更宽松的 reverse 距离
            if rear < self.reverse_stop_dist:
                self.last_block_front = True
                cmd.linear.x = 0.0
            elif rear < self.reverse_slow_dist:
                cmd.linear.x = max(cmd.linear.x, -self.reverse_slow_v)

        if cmd.linear.y > 0.0 and left_danger < self.side_stop_dist:
            self.last_block_left = True
            cmd.linear.y = 0.0
        if cmd.linear.y < 0.0 and right_danger < self.side_stop_dist:
            self.last_block_right = True
            cmd.linear.y = 0.0

        # ★ 只在前方有障碍且正在前进时触发前向阻塞（倒车时不检查前方）
        if cmd.linear.x > 0.0 and front_danger < self.front_stop_dist:
            self.last_block_front = True
            cmd.linear.x = 0.0

        if abs(cmd.linear.x) < self.min_v:
            cmd.linear.x = 0.0
        if abs(cmd.linear.y) < self.min_v:
            cmd.linear.y = 0.0
        return cmd
    def apply_laser_safety_relaxed(self, cmd):
        old_front_stop = self.front_stop_dist
        old_side_stop = self.side_stop_dist
        old_any_stop = self.any_stop_dist
        try:
            self.front_stop_dist = min(self.front_stop_dist, self.enter_relaxed_front_stop_dist)
            self.side_stop_dist = min(self.side_stop_dist, self.enter_relaxed_side_stop_dist)
            self.any_stop_dist = min(self.any_stop_dist, self.enter_relaxed_any_stop_dist)
            return self.apply_laser_safety(cmd)
        finally:
            self.front_stop_dist = old_front_stop
            self.side_stop_dist = old_side_stop
            self.any_stop_dist = old_any_stop

    def apply_exit_laser_safety(self, cmd):
        front = self.get_sector_min_range(-15, 15)
        rear = min(self.get_sector_min_range(160, 180), self.get_sector_min_range(-180, -160))
        left_side = self.get_sector_min_range(55, 125)
        right_side = self.get_sector_min_range(-125, -55)
        nearest = min(front, rear, left_side, right_side)

        if nearest < self.any_stop_dist:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            return cmd
        if cmd.linear.x > 0.0 and front < self.front_stop_dist:
            cmd.linear.x = 0.0
        if cmd.linear.x < 0.0 and rear < self.front_stop_dist:
            cmd.linear.x = 0.0
        if cmd.linear.y > 0.0 and left_side < self.side_stop_dist:
            cmd.linear.y = 0.0
        if cmd.linear.y < 0.0 and right_side < self.side_stop_dist:
            cmd.linear.y = 0.0
        if abs(cmd.linear.x) < self.min_v:
            cmd.linear.x = 0.0
        if abs(cmd.linear.y) < self.min_v:
            cmd.linear.y = 0.0
        cmd.angular.z = 0.0
        return cmd

    def lookup_robot_pose(self):
        try:
            self.tf_listener.waitForTransform(
                self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(0.5))
            trans, rot = self.tf_listener.lookupTransform(
                self.map_frame, self.base_frame, rospy.Time(0))
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            return trans[0], trans[1], yaw
        except:
            return None
    def distance_to_point(self, x, y):
        pose = self.lookup_robot_pose()
        if pose is None:
            return None
        return math.hypot(x - pose[0], y - pose[1])

    def is_robot_near_point(self, x, y, tolerance):
        d = self.distance_to_point(x, y)
        return d is not None and d < tolerance

    def get_sector_min_range(self, deg_min, deg_max):
        if self.latest_scan is None:
            return float("inf")
        msg = self.latest_scan
        if msg.angle_increment == 0.0:
            return float("inf")
        a0, a1 = math.radians(deg_min), math.radians(deg_max)
        if a0 > a1:
            a0, a1 = a1, a0
        rmin = float("inf")
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            a = msg.angle_min + i * msg.angle_increment
            if a0 <= a <= a1 and r < rmin:
                rmin = r
        return rmin

    def stop_robot(self, gentle=False):
        if gentle and self.enable_cmd_smoothing:
            rate = rospy.Rate(20)
            for _ in range(6):
                self.publish_cmd(Twist())
                rate.sleep()
            self.last_cmd = Twist()
            self.last_cmd_time = rospy.Time.now()
            self.cmd_pub.publish(Twist())
            return
        self.last_cmd = Twist()
        self.last_cmd_time = rospy.Time.now()
        for _ in range(8):
            self.cmd_pub.publish(Twist())
            rospy.sleep(0.03)

    @staticmethod
    def clamp(v, vmin, vmax):
        return max(vmin, min(vmax, v))

    @staticmethod
    def limit_delta(target, current, max_delta):
        if target > current + max_delta:
            return current + max_delta
        if target < current - max_delta:
            return current - max_delta
        return target


def wait_for_manual_start_or_autostart():
    auto_start = rospy.get_param('~auto_start', False)
    if auto_start:
        rospy.loginfo("auto_start=True, 跳过键盘输入等待")
        return True
    while not rospy.is_shutdown():
        try:
            user_input = raw_input("请输入1开始比赛: ")
        except (EOFError, IOError):
            rospy.logwarn("当前启动方式没有可交互输入, 自动继续")
            return True
        if user_input == '1':
            return True
    return False


def main():
    rospy.init_node('navigation_demo', anonymous=True)

    goalListX = rospy.get_param('~goalListX', '2.0, 2.0')
    goalListY = rospy.get_param('~goalListY', '2.0, 4.0')
    goalListYaw = rospy.get_param('~goalListYaw', '0, 90.0')

    def parse_param(s):
        return [x.strip() for x in s.split(',') if x.strip()]

    x_list = parse_param(goalListX)
    y_list = parse_param(goalListY)
    yaw_list = parse_param(goalListYaw)

    if len(x_list) != len(y_list) or len(x_list) != len(yaw_list):
        rospy.logerr("目标点参数长度不匹配!")
        sys.exit(1)

    try:
        goals = [[float(x), float(y), float(yaw)] for x, y, yaw in zip(x_list, y_list, yaw_list)]
    except ValueError as e:
        rospy.logerr("参数转换失败: %s", str(e))
        sys.exit(1)

    r = rospy.Rate(1)
    navi = navigation_demo()

    navi._wait_imu_ready(timeout=30.0, stable_time=3.0)
    navi.set_pose()

    if not wait_for_manual_start_or_autostart():
        return

    navi.publish_audio()
    rospy.loginfo("等待语音识别结果...")
    start_time = rospy.Time.now()
    while not rospy.is_shutdown():
        if navi.start_flag:
            navi.tts_client("比赛开始")
            break
        if (rospy.Time.now() - start_time).to_sec() > 20:
            navi.tts_client("比赛开始")
            break
        r.sleep()

    # ---- 阶段一: 线索点 ----
    math_points = [9, 10, 11, 12]
    llm_answers = []
    for point in math_points:
        rospy.loginfo("前往线索点%d...", point)
        navi.current_goal_index = point
        navi.park_at_point(goals[point][0], goals[point][1], goals[point][2], enable_precise=True)
        rospy.sleep(1)
        rospy.set_param('/ocr_det', 1)
        rospy.sleep(1)
        ocr_result = navi.call_ocr_detection_service()
        if ocr_result:
            llm_result = navi.llm_client(ocr_result)
            try:
                llm_int = int(llm_result)
                if llm_int in llm_to_point_mapping:
                    navi.tts_client("获取线索{}号".format(llm_int))
                    llm_answers.append(llm_result)
                else:
                    navi.tts_client("线索识别失败")
            except ValueError:
                navi.tts_client("线索识别失败")

        if navi.last_successful_entry is not None:
            rospy.loginfo("OCR完成, 退出线索点")
            navi.exit_from_entry(navi.last_successful_entry)
            navi.stop_robot()
            navi.last_successful_entry = None

    rospy.loginfo("所有答案: %s", llm_answers)

    # ---- 阶段二: 任务点 ----
    for i, answer in enumerate(llm_answers):
        try:
            llm_result = int(answer)
            if llm_result in llm_to_point_mapping:
                target_point = llm_to_point_mapping[llm_result]
                navi.current_goal_index = target_point
                navi.park_at_point(goals[target_point][0], goals[target_point][1],
                                   goals[target_point][2], enable_precise=True)
                navi.tts_client("到达任务点{}号".format(target_point))
                rospy.sleep(2)

                if navi.last_successful_entry is not None:
                    rospy.loginfo("任务点完成, 退出")
                    navi.exit_from_entry(navi.last_successful_entry)
                    navi.stop_robot()
                    navi.last_successful_entry = None
        except ValueError:
            pass

    # ---- 阶段三: 终点(不退出) ----
    navi.current_goal_index = 13
    navi.tts_client("前往终点")
    if not navi.park_at_point(goals[13][0], goals[13][1], goals[13][2], enable_precise=True):
        navi.park_at_point(goals[13][0], goals[13][1], goals[13][2], enable_precise=True)
    navi.tts_client("到达终点, 比赛结束")
    navi.play_audio(music_end_path)

    while not rospy.is_shutdown():
        r.sleep()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        pass
    except Exception as e:
        try:
            rospy.logerr("navigation_demo 主线程异常退出: %s", str(e))
            rospy.logerr(traceback.format_exc())
        except Exception:
            sys.stderr.write("navigation_demo 主线程异常退出: %s\n" % str(e))
            traceback.print_exc()
        raise





