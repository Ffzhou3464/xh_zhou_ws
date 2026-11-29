#!/usr/bin/env python2
# -*- coding: utf-8 -*-
'''
Copyright (c) [Zachary]
本代码受版权法保护，未经授权禁止任何形式的复制、分发、修改等使用行为。
Author:Zachary

=============================================================================
模块概述：机器人比赛全自主导航系统
=============================================================================
整体流程：
  1. 从 ROS 参数服务器加载目标点列表（X/Y/Yaw 三个逗号分隔字符串）
  2. 等 IMU 稳定 → 设置 AMCL 初始位姿
  3. 等串口输入 "1" 或语音唤醒词 "开始"（20s 超时兜底）
  4. 依次去 4 个数学线索点（index 9~12）：
     - move_base 导航到位 → OCR 拍照识别题目 → LLM 大模型求解
     - 答案数字映射到任务点编号（llm_to_point_mapping）
  5. 按答案顺序逐一精停到任务点（index 0~8）
  6. 精停到终点（index 13）→ 播放结束音乐

核心导航架构（精停模式 park_at_point）：
  目标区域开阔 ? → try_direct_goal_center() 直接 move_base 到位
        ↓ 否（有障碍物）
  生成 4 个入口（上/下/左/右）
        ↓
  综合 LiDAR 点云评分排序入口
        ↓
  逐个尝试入口：goto_entry() → align_to_yaw() → enter_to_target_box()
        ↓ 成功
  exit_from_entry() 退出一小段，完成
=============================================================================
'''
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
from std_srvs.srv import Trigger, TriggerRequest
from abot_vlm.srv import LLMQuery
from TTS_audio.srv import StringService, StringServiceRequest

# 比赛结束音乐文件路径（硬编码，部署时需确认存在）
music_end_path = "/home/abot/xh_zhou_ws/src/robot_slam/end_voice/1.mp3"

# =============================================================================
# LLM 答案 → 任务点编号映射表
# 例如：LLM 算出答案 31 → 去目标点列表的第 0 号点
# 映射逻辑：十位=组号(3/4/5)，个位=组内编号(0/1/2)
#   - 31/32/33 → index 0/1/2（第一组三个任务点）
#   - 40/41/42 → index 3/4/5（第二组三个任务点）
#   - 49/50/51 → index 6/7/8（第三组三个任务点）
# =============================================================================
llm_to_point_mapping = {
    31: 0,
    32: 1,
    33: 2,
    40: 3,
    41: 4,
    42: 5,
    49: 6,
    50: 7,
    51: 8
}


# =============================================================================
# 工具函数：角度归一化到 [-π, π]
# 参数 a：任意弧度值
# 返回：归一化后的弧度值
# 用法：消除多圈旋转后的累积角度，使误差计算不受圈数影响
# =============================================================================
def normalize_angle(a):
    # 大于 π 就不停减 2π
    while a > math.pi:
        a -= 2.0 * math.pi
    # 小于 -π 就不停加 2π
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# =============================================================================
# 工具函数：偏航角 → 四元数
# 参数 yaw：绕 Z 轴的旋转弧度
# 返回：[x, y, z, w] 四元数列表
# =============================================================================
def yaw_to_quat(yaw):
    # 调用 tf 库，roll=0 pitch=0 yaw=给定值
    return tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)


# =============================================================================
# 导航主类
# 职责：
#   - 比赛编排（语音唤醒、OCR、LLM、TTS、move_base）
#   - 精停控制（入口识别、排序、入库、退框）
#   - 激光安全（多扇区检测、急停、减速、后退脱困）
#   - 命令平滑（加速度限幅）
# =============================================================================
class navigation_demo:
    def __init__(self):
        # =====================================================
        # 比赛编排：publishers / services / subscriber
        # =====================================================

        # 发 /initialpose 给 AMCL，设置机器人初始位姿（含协方差）
        self.set_pose_pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=5)

        # 发 /voiceWords，播报到点语音提示
        self.arrive_pub = rospy.Publisher('/voiceWords', String, queue_size=10)

        # 发 voiceWakeup，唤醒语音识别模块开始监听
        self.wakeup_pub = rospy.Publisher('voiceWakeup', String, queue_size=10)

        # move_base action 客户端（导航规划+执行）
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)

        # 等 move_base action server 上线，最多等 60 秒
        self.move_base.wait_for_server(rospy.Duration(60))

        # OCR 识别服务：拍照 → 提取文字 → 返回题目字符串
        self.ocr_detection_service = rospy.ServiceProxy('/ocr_detection', Trigger)

        # LLM 大模型服务：输入数学题文字 → 返回数字答案
        self.llm_query = rospy.ServiceProxy('llm_query', LLMQuery)

        # TTS 语音合成服务：输入文字 → 语音播放
        self.tts_service = rospy.ServiceProxy('tts_service', StringService)

        # 订阅语音识别过滤后的结果
        self.voice_sub = rospy.Subscriber('/voice_filtered', String, self.voice_callback, queue_size=10)

        # 语音唤醒标志：True=已唤醒，可以开始执行任务
        self.start_flag = False

        # =====================================================
        # 精停参数（全部从 ROS param server 加载，~ 表示私有命名空间）
        # 调参时修改 launch 文件即可，无需改代码
        # =====================================================

        # --- 直接导航到目标中心（无障碍时走这个） ---
        # 开关：是否允许直接导航到目标中心
        self.enable_direct_center = rospy.get_param("~enable_direct_center", True)
        # 直接导航 move_base 超时时间（秒）
        self.direct_center_timeout = rospy.get_param("~direct_center_timeout", 4.5)
        # 直接导航到位判定的距禈容差（米），超时但距禈在此范围内也算成功
        self.direct_center_tolerance = rospy.get_param("~direct_center_tolerance", 0.07)
        # 开关：机器人当前位置到目标的路径被挡时跳过直接导航
        self.skip_direct_if_path_blocked = rospy.get_param("~skip_direct_if_path_blocked", True)
        # 判断路径被挡用的走廊宽度（米）
        self.current_path_width = rospy.get_param("~current_path_width", 0.38)
        # 走廊内最少激光点数，≥此数认为路径被挡
        self.current_path_min_points = int(rospy.get_param("~current_path_min_points", 4))

        # --- 入口生成参数 ---
        # 入口点距目标中心的偏移距禈（米）：在目标前后左右 0.34m 处设入口
        self.entry_offset = rospy.get_param("~entry_offset", 0.40)
        # XY 方向到位判定容差（米）
        self.xy_tolerance = rospy.get_param("~xy_tolerance", 0.06)

        # --- 入口识别总开关 ---
        # True=用激光点云智能评分排序入口，False=按距机器人远近排序
        self.enable_entry_recognition = rospy.get_param("~enable_entry_recognition", True)

        # --- 目标点四面条带辅助检测 ---
        # 目标 box 的半边长（米），在目标周围画一个 0.48m×0.48m 的正方形
        self.target_box_half_size = rospy.get_param("~target_box_half_size", 0.20)
        # 侧面检测条带宽度（米），贴合 box 边缘的检测区域宽度
        self.side_detect_width = rospy.get_param("~side_detect_width", 0.08)
        # 条带内最少激光点数，≥此数判定该侧被遮挡
        self.side_detect_min_points = int(rospy.get_param("~side_detect_min_points", 5))

        # --- 圆形开孔检测（在目标周围画圆环，统计各方向激光点数找开口） ---
        # 总开关
        self.enable_opening_circle_detect = rospy.get_param("~enable_opening_circle_detect", True)
        # 检测圆环半径（米），即以目标为圆心哪个距禈的环
        self.opening_detect_radius = rospy.get_param("~opening_detect_radius", 0.25)
        # 圆环宽度（米），内外径差
        self.opening_ring_width = rospy.get_param("~opening_ring_width", 0.06)
        # max-min 差值 ≥ 此数才认为"找到了明确的开口方向"
        self.opening_min_clear_diff = int(rospy.get_param("~opening_min_clear_diff", 3))
        # 确认的最佳开口方向加分（负数=降低分数=更优先）
        self.opening_best_bonus = rospy.get_param("~opening_best_bonus", 55.0)
        # 非最佳开口方向罚分
        self.opening_not_best_penalty = rospy.get_param("~opening_not_best_penalty", 28.0)
        # 开孔点数权重（乘以该方向的激光点数加到分上）
        self.opening_count_weight = rospy.get_param("~opening_count_weight", 11.0)
        # 开口检测不确信时的惩罚分（0=不加罚）
        self.opening_unknown_penalty = rospy.get_param("~opening_unknown_penalty", 0.0)

        # --- 入口到目标的路径走廊检测 ---
        # 走廊宽度（米），检测入口到目标这段路径上有没有障碍物
        self.path_corridor_width = rospy.get_param("~path_corridor_width", 0.42)
        # 走廊内最少激光点数，≥此数认为走廊有障碍
        self.path_corridor_min_points = int(rospy.get_param("~path_corridor_min_points", 6))
        # 走廊起点忽略距禈（米），太靠近入口的激光不管
        self.path_corridor_ignore_near_start = rospy.get_param("~path_corridor_ignore_near_start", 0.06)
        # 走廊终点忽略距禈（米），太靠近目标中心的激光不管
        self.path_corridor_ignore_near_goal = rospy.get_param("~path_corridor_ignore_near_goal", 0.08)

        # --- 旧版 corridor 参数（保留作为辅助评分项） ---
        # 走廊宽度
        self.corridor_width = rospy.get_param("~corridor_width", 0.32)
        # 走廊内最少点数
        self.corridor_min_points = int(rospy.get_param("~corridor_min_points", 5))

        # --- 激光扫描记忆 ---
        # 记忆窗口（秒），合并最近 0.8s 内的多帧激光点云防止一帧数据不够
        self.scan_memory_time = rospy.get_param("~scan_memory_time", 1.2)
        # 识别最大范围（米），只关心距目标 1.6m 以内的激光点
        self.recognition_max_range = rospy.get_param("~recognition_max_range", 1.2)
        # 最多尝试的入口数量
        self.max_entries_to_try = int(rospy.get_param("~max_entries_to_try", 4))
        # 激光点云记忆列表：[ (timestamp, [(x1,y1), (x2,y2), ...]), ... ]
        self.scan_memory = []

        # --- L 型挡板停车接受条件（停车时前方有障碍物也可以接受的判据） ---
        # 距禈 ≤ 此值且偏航+前方矩离满足条件也认为停好
        self.obstacle_park_accept_dist = rospy.get_param("~obstacle_park_accept_dist", 0.16)
        # 前方矩离下限（米），停好后前方最近的障碍物应 ≥ 此值
        self.obstacle_park_front_min = rospy.get_param("~obstacle_park_front_min", 0.17)
        # 前方矩离上限（米），停好后前方最近的障碍物应 ≤ 此值
        self.obstacle_park_front_max = rospy.get_param("~obstacle_park_front_max", 0.24)
        # 停车偏航容忍度（弧度）
        self.obstacle_park_yaw_tolerance = rospy.get_param("~obstacle_park_yaw_tolerance", 0.10)
        # 入库最少行走矩离（米），走了这么远才允许触发障碍物停车判定
        self.obstacle_park_enter_travel_min = rospy.get_param("~obstacle_park_enter_travel_min", 0.30)

        # --- 入库深度 ---
        # 实际停车点在目标中心向入口方向再深入一点（米）
        self.park_deep_offset = rospy.get_param("~park_deep_offset", 0.10)

        # --- 成功后退出框架 ---
        # 开关：停到位后是否自动退出 box
        self.exit_after_success = rospy.get_param("~exit_after_success", True)
        # 退出距离（米），倒车这么多就算退出完成
        self.exit_distance = rospy.get_param("~exit_distance", 0.24)
        # 退出速度（米/秒）
        self.exit_speed = rospy.get_param("~exit_speed", 0.090)

        # --- 偏航对准参数（align_to_yaw 用） ---
        # 偏航角到位容差（弧度）
        self.yaw_tolerance = rospy.get_param("~yaw_tolerance", 0.12)
        # 对准总超时（秒）
        self.align_timeout = rospy.get_param("~align_timeout", 10.0)
        # 偏航 PD 控制器比例增益
        self.kp_yaw = rospy.get_param("~kp_yaw", 1.20)
        # 偏航 PD 控制器微分增益（阻尼项，抑制超调振荡）
        self.kd_yaw = rospy.get_param("~kd_yaw", 2.50)
        # 对准阶段最大角速度（弧度/秒）
        self.max_align_wz = rospy.get_param("~max_align_wz", 0.90)
        # 入库阶段最大角速度（弧度/秒），比对准阶段更慢更稳
        self.max_enter_wz = rospy.get_param("~max_enter_wz", 0.40)
        # 入库阶段偏航 P 控制增益（独立于 kp_yaw，通常更小）
        self.kp_enter_yaw = rospy.get_param("~kp_enter_yaw", 0.80)
        # 超时后接受的偏航误差宽松阈值（弧度）
        self.align_accept_yaw_error = rospy.get_param("~align_accept_yaw_error", 0.30)

        # --- move_base 到入口的导航参数 ---
        # move_base 导航超时（秒）
        self.nav_timeout = rospy.get_param("~nav_timeout", 30.0)
        # 入口到达判定容差（米），move_base 失败但在这个距禈内也算到
        self.entry_reached_tolerance = rospy.get_param("~entry_reached_tolerance", 0.18)

        # --- P 控制直驱入口（move_base 失败后的降级方案） ---
        # 直驱超时（秒）
        self.direct_entry_timeout = rospy.get_param("~direct_entry_timeout", 8.0)
        # 直驱 P 控制增益
        self.direct_entry_kp = rospy.get_param("~direct_entry_kp", 0.78)
        # 直驱最大线速度（米/秒）
        self.direct_entry_max_v = rospy.get_param("~direct_entry_max_v", 0.115)
        # 直驱到位判定距禈（米）
        self.direct_entry_tolerance = rospy.get_param("~direct_entry_tolerance", 0.16)
        # 直驱启动的最大距禈（米），距入口超过此值不用直驱
        self.direct_entry_start_max_dist = rospy.get_param("~direct_entry_start_max_dist", 3.0)
        # 连续被激光阻塞多少帧触发后退
        self.direct_block_max_count = max(3, int(rospy.get_param("~direct_block_max_count", 3)))
        # 连续无进展多少帧触发后退
        self.direct_no_progress_max_count = max(32, int(rospy.get_param("~direct_no_progress_max_count", 32)))

        # --- 脱困（后退避障） ---
        # 后退持续时长（秒）
        self.backoff_time = rospy.get_param("~backoff_time", 0.7)
        # 后退速度（米/秒）
        self.backoff_speed = rospy.get_param("~backoff_speed", 0.085)

        # --- 入库控制（enter_to_target_box 用） ---
        # 入库总超时（秒）
        self.enter_timeout = rospy.get_param("~enter_timeout", 20.0)
        # 入库 P 控制增益
        self.kp_enter = rospy.get_param("~kp_enter", 1.12)
        # 入库最大线速度（米/秒）
        self.max_enter_v = rospy.get_param("~max_enter_v", 0.120)
        # 入库减速段距禈（米），距目标 < 此值开始减速
        self.slow_dist = rospy.get_param("~slow_dist", 0.13)
        # 入库精调段距禈（米），距目标 < 此值用最慢速
        self.precise_dist = rospy.get_param("~precise_dist", 0.06)
        # 减速段速度（米/秒）
        self.slow_v = rospy.get_param("~slow_v", 0.070)
        # 精调段速度（米/秒）
        self.precise_v = rospy.get_param("~precise_v", 0.028)
        # 最小速度阈值（米/秒），低于此值直接置零防蠕动
        self.min_v = rospy.get_param("~min_v", 0.004)

        # --- 激光安全参数（apply_laser_safety 用） ---
        # 激光话题名
        self.scan_topic = rospy.get_param("~scan_topic", "/scan_filtered")
        # 前向急停距禈（米）
        self.front_stop_dist = rospy.get_param("~front_stop_dist", 0.17)
        # 前向减速距禈（米），在这个范围内减速但不停
        self.front_slow_dist = rospy.get_param("~front_slow_dist", 0.30)
        # 前向减速后的限制速度（米/秒）
        self.front_slow_v = rospy.get_param("~front_slow_v", 0.034)
        # 侧向急停距禈（米）
        self.side_stop_dist = rospy.get_param("~side_stop_dist", 0.21)
        # 任意方向急停距禈（米），最近物体小于此值全停
        self.any_stop_dist = rospy.get_param("~any_stop_dist", 0.085)
        # 入库阶段连续阻塞多少帧触发后退
        self.max_block_count = max(2, int(rospy.get_param("~max_block_count", 2)))

        # 上次阻塞方向标志（供后退脱困选择方向用）
        self.last_block_front = False   # 前方被挡
        self.last_block_left = False    # 左侧被挡
        self.last_block_right = False   # 右侧被挡
        self.last_block_any = False     # 任意方向被挡（距禈 < any_stop_dist）

        # --- TF 坐标系 ---
        # 全局地图坐标系
        self.map_frame = rospy.get_param("~map_frame", "map")
        # 机器人基座坐标系
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")

        # --- 命令平滑参数 ---
        # 开关：是否对发出的 cmd_vel 做加速度限幅
        self.enable_cmd_smoothing = rospy.get_param("~enable_cmd_smoothing", True)
        # X（前进）方向最大加速度（m/s²）
        self.max_acc_x = rospy.get_param("~max_acc_x", 0.90)
        # Y（横向）方向最大加速度（m/s²）
        self.max_acc_y = rospy.get_param("~max_acc_y", 0.90)
        # 角加速度最大（rad/s²）
        self.max_acc_wz = rospy.get_param("~max_acc_wz", 2.20)

        # 上一帧发送的 cmd_vel 及时间戳，用于加速度限幅计算
        self.last_cmd = Twist()
        self.last_cmd_time = rospy.Time.now()

        # --- 运行时状态 ---
        # 最新收到的激光扫描数据
        self.latest_scan = None
        # 订阅激光话题
        self.scan_sub = rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb, queue_size=1)
        # cmd_vel 发布者，控制底盘运动
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1000)
        # TF 监听器，查询坐标系变换
        self.tf_listener = tf.TransformListener()

        rospy.loginfo("导航节点已初始化，输入1唤醒语音识别")

    # =========================================================
    # 比赛编排方法
    # =========================================================

    # =============================================================================
    # 等待 IMU 数据就绪并稳定
    # 参数：
    #   timeout — 等待首条 IMU 数据的超时（秒），默认 30
    #   stable_time — 首条数据到达后额外等待的稳定时间（秒），默认 3
    # 返回：True=IMU 就绪，False=超时但仍可继续比赛
    # 说明：IMU covariance[0] < 0.01 说明已收敛，等 3s；否则多等 2s 让滤波器收敛
    # =============================================================================
    def _wait_imu_ready(self, timeout=30.0, stable_time=3.0):
        rospy.loginfo("正在等待 IMU 数据就绪...")
        try:
            # 阻塞等 /imu/data 话题来第一条消息
            imu_msg = rospy.wait_for_message('/imu/data', Imu, timeout=timeout)
            # 取 orientation 协方差矩阵第一个元素，反映偏航估计的不确定度
            cov0 = imu_msg.orientation_covariance[0]
            rospy.loginfo("IMU 首条数据已到达, 协方差[0]=%.6f", cov0)
            if cov0 < 0.01:
                # covariance 很小说明滤波器已收敛，按标准时间等
                rospy.sleep(stable_time)
            else:
                # 收敛不充分，额外多等 2s
                rospy.sleep(stable_time + 2.0)
            rospy.loginfo("IMU 就绪检查通过！")
            return True
        except rospy.ROSException:
            # 超时不阻塞比赛，继续执行
            rospy.logwarn("IMU 数据超时, 无IMU保障继续比赛")
            return False

    # =============================================================================
    # 发两次语音唤醒指令（间隔 1s），启动语音识别模块
    # =============================================================================
    def publish_audio(self):
        publish_count = 2
        while not rospy.is_shutdown() and publish_count > 0:
            # 往 voiceWakeup 话题发 "wakeup" 字符串
            self.wakeup_pub.publish("wakeup")
            rospy.loginfo("已发送语音识别唤醒指令...")
            publish_count -= 1
            rospy.Rate(1).sleep()  # 1Hz = 等 1 秒

    # =============================================================================
    # 语音识别回调：/voice_filtered 话题收到消息时触发
    # 参数 msg：识别到的文本
    # 说明：start_flag 一旦置 True 就不再重置，后续语音不会再触发
    # =============================================================================
    def voice_callback(self, msg):
        # 已唤醒则忽略后续语音
        if self.start_flag:
            return
        text = msg.data.strip()
        rospy.loginfo("收到过滤后语音: %s", text)
        if text == "开始":
            rospy.loginfo("检测到开始信号")
            self.start_flag = True  # 置位，触发 main 中的等待循环退出

    # =============================================================================
    # 播放指定路径的 MP3 音频文件
    # 参数 audio_path：音频文件的绝对路径
    # 说明：通过 os.system 调用 mplayer 命令行播放，依赖系统安装 mplayer
    # =============================================================================
    def play_audio(self, audio_path):
        rospy.loginfo("开始播放音频: %s", audio_path)
        try:
            # 调 mplayer，ALSA 音频输出，不显示界面，不打印信息
            os.system('mplayer -ao alsa -nolirc -really-quiet %s > /dev/null 2>&1' % audio_path)
            rospy.loginfo("音频播放完成: %s", audio_path)
        except Exception as e:
            rospy.logerr("音频播放失败: %s，路径: %s", str(e), audio_path)

    # =============================================================================
    # TTS 文字转语音客户端
    # 参数 text：要朗读的中文字符串
    # 说明：先等 tts_service 上线，再发 StringServiceRequest 请求
    # =============================================================================
    def tts_client(self, text):
        rospy.wait_for_service('tts_service')
        try:
            rospy.loginfo("开始TTS合成与播放: %s", text)
            request = StringServiceRequest(text)
            response = self.tts_service(request)
            rospy.loginfo("TTS播放完成，响应: %s", response.result)
        except rospy.ServiceException as e:
            rospy.logerr("TTS Client call failed: %s", str(e))

    # =============================================================================
    # LLM 大模型查询客户端
    # 参数 query：题目文本（OCR 识别结果）
    # 返回：LLM 答案字符串（数字）
    # =============================================================================
    def llm_client(self, query):
        rospy.wait_for_service('llm_query')
        try:
            response = self.llm_query(query)
            return response.result
        except rospy.ServiceException as e:
            rospy.logerr("LLM Service call failed: %s", e)

    # =============================================================================
    # OCR 检测服务客户端：拍照 → 识别文字
    # 返回：识别到的文本字符串，空则返回 ""
    # 说明：调 /ocr_detection 服务(Trigger)，无需参数
    # =============================================================================
    def call_ocr_detection_service(self):
        rospy.loginfo("等待服务 /ocr_detection 可用...")
        rospy.wait_for_service('/ocr_detection')
        try:
            request = TriggerRequest()
            response = self.ocr_detection_service(request)
            rospy.loginfo("OCR识别结果: %s", response.message)
            if not response.message:
                rospy.logwarn("OCR识别结果为空")
                return ""
            return response.message
        except rospy.ServiceException as e:
            rospy.logerr("OCR服务调用失败: %s", e)
            return ""

    # =============================================================================
    # 设置 AMCL 初始位姿
    # 参数：
    #   x,y — map 系坐标（None 则从 param server 读默认值 0.0）
    #   yaw — 偏航角度数（None 则从 param server 读默认值 0.0）
    # 说明：构造 PoseWithCovarianceStamped 消息，以协方差对角阵 0.01 发 3 次
    #       多发 3 次确保 AMCL 收到，协方差小=告诉 AMCL"我很确定自己的位置"
    # =============================================================================
    def set_pose(self, x=None, y=None, yaw=None):
        # 参数未提供则读 ROS param
        if x is None:
            x = rospy.get_param('~initial_pose_x', 0.0)
        if y is None:
            y = rospy.get_param('~initial_pose_y', 0.0)
        if yaw is None:
            yaw = rospy.get_param('~initial_pose_yaw', 0.0)
        # 协方差对角值，越小表示越确信
        init_cov = rospy.get_param('~initial_pose_cov', 0.01)

        # 构造 PoseWithCovarianceStamped 消息
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        # 度数转弧度 → 四元数
        q = transformations.quaternion_from_euler(0.0, 0.0, yaw / 180.0 * pi)
        pose.pose.pose.orientation.x = q[0]
        pose.pose.pose.orientation.y = q[1]
        pose.pose.pose.orientation.z = q[2]
        pose.pose.pose.orientation.w = q[3]
        # 6×6 协方差矩阵（按行主序展为 36 元素数组）
        # 只设 x, y, yaw 的对角，z/roll/pitch 为 0（地面机器人不用）
        pose.pose.covariance = [
            init_cov, 0, 0, 0, 0, 0,
            0, init_cov, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0,
            0, 0, 0, init_cov, 0, 0,
            0, 0, 0, 0, init_cov, 0,
            0, 0, 0, 0, 0, init_cov
        ]
        rospy.loginfo("设置AMCL初始位姿: x=%.2f y=%.2f yaw=%.1f°", x, y, yaw)
        # 发 3 次确保送达（UDP 风格没有 ACK）
        for _ in range(3):
            self.set_pose_pub.publish(pose)
            rospy.sleep(0.1)
        rospy.sleep(0.5)

    # =============================================================================
    # move_base 导航完成回调
    # 参数 status：GoalStatus 中的状态码
    # 参数 result：MoveBaseResult
    # 说明：导航成功后往 /voiceWords 发播报指令
    # =============================================================================
    def _done_cb(self, status, result):
        rospy.loginfo("导航完成! status:%d result:%s", status, result)
        self.arrive_pub.publish("arrived to target point")

    # =============================================================================
    # move_base 导航激活回调（move_base 开始执行时触发）
    # =============================================================================
    def _active_cb(self):
        rospy.loginfo("[Navi] 导航已激活")

    # =============================================================================
    # move_base 导航反馈回调（执行过程中周期性触发）
    # 此处留空，不需要实时反馈
    # =============================================================================
    def _feedback_cb(self, feedback):
        pass

    # =============================================================================
    # 取消所有 move_base 导航目标
    # =============================================================================
    def cancel(self):
        self.move_base.cancel_all_goals()
        return True

    # =========================================================
    # 统一导航入口
    #   enable_precise=True  → 完整精停（任务点，含入口识别+入库+退框）
    #   enable_precise=False → 简单 move_base（线索点/终点）
    # =========================================================

    # =============================================================================
    # 统一导航入口：走到 (x,y) 并面朝 yaw_deg
    # 参数：
    #   x, y — 目标点在 map 坐标系的位置
    #   yaw_deg — 目标偏航角（度数）
    #   enable_precise — True=精停模式(默认), False=快速模式(只调 move_base)
    # 返回：True=成功到位, False=失败
    #
    # 精停模式流程：
    #   1. 收集 LiDAR 点云 → 判断目标区域是否开阔
    #   2. 开阔 → 直接 move_base 到目标中心
    #   3. 有障碍 → 生成 4 入口(上下左右) → 评分排序 → 逐个尝试：
    #      goto_entry() → align_to_yaw() → enter_to_target_box() → exit_from_entry()
    # =============================================================================
    def park_at_point(self, x, y, yaw_deg, enable_precise=True):
        # 保存目标信息供后续子函数使用
        self.target_x = x
        self.target_y = y
        self.target_yaw_deg = yaw_deg
        self.target_yaw = math.radians(yaw_deg)  # 转弧度存一份

        # 快速模式：不搞精停，直接 move_base
        if not enable_precise:
            rospy.loginfo("[Park] 快速模式: x=%.3f y=%.3f yaw=%.1f", x, y, yaw_deg)
            return self._goto_simple(x, y, yaw_deg)

        rospy.loginfo("[Park] 精停模式: x=%.3f y=%.3f yaw=%.1f", x, y, yaw_deg)

        # 第一步：收集激光点云（在 map 系下），供后续所有判断使用
        points = self.collect_scan_points_in_map()

        # 第二步：判断目标区域是否四面开阔
        if self.is_target_area_open(points):
            rospy.loginfo("[Park] 目标区域开阔 → 直接导航")
            ok = self.try_direct_goal_center()
            if ok:
                rospy.loginfo("[Park] SUCCESS: direct center")
                self.stop_robot()
                return True
            rospy.logerr("[Park] 直接导航失败")
            self.stop_robot()
            return False

        # 第三步：目标区域有障碍物，走入口模式
        rospy.loginfo("[Park] 目标区域有障碍物 → 入口模式")
        entries = self.generate_entries()  # 生成上下左右 4 个入口

        # 第四步：对入口排序
        if self.enable_entry_recognition:
            # 智能评分：综合 LiDAR 开口检测 + 路径走廊 + 侧面遮挡
            entries = self.sort_entries_by_obstacle_score(entries)
        else:
            # 简单排序：距机器人最近的排前面
            entries = self.sort_entries_by_robot_position(entries)

        # 限制尝试入口数量
        if self.max_entries_to_try > 0 and self.max_entries_to_try < len(entries):
            entries = entries[:self.max_entries_to_try]

        rospy.loginfo("[Park] Entry order: %s", ",".join([e["name"] for e in entries]))

        # 第五步：逐个尝试入口
        for i, entry in enumerate(entries):
            rospy.loginfo("[Park] Try entry %d/%d: %s score=%.3f opening=%d path=%d side=%s",
                          i + 1, len(entries), entry["name"],
                          entry.get("score", -1.0), entry.get("opening_count", -1),
                          entry.get("path_count", -1), str(entry.get("side_blocked", None)))

            # 5a. 导航到入口点
            ok = self.goto_entry(entry)
            if not ok:
                self.stop_robot()
                rospy.sleep(0.2)
                continue  # 这个入口走不通，试下一个

            # 取消 move_base 残余目标，停车
            self.move_base.cancel_all_goals()
            rospy.sleep(0.2)
            self.stop_robot()

            # 5b. 原地旋转对准目标偏航角
            align_ok = self.align_to_yaw(entry["target_yaw"])
            if not align_ok:
                # 检查当前偏航误差是否在宽松阈值内
                yaw_err_now = self.get_yaw_error(entry["target_yaw"])
                if yaw_err_now is not None and abs(yaw_err_now) < self.align_accept_yaw_error:
                    rospy.logwarn("[Park] Yaw align acceptable (err=%.3f)", yaw_err_now)
                else:
                    self.stop_robot()
                    rospy.sleep(0.2)
                    continue  # 偏航差太多，换入口

            # 5c. 沿轴向入库到目标 box 内
            enter_ok = self.enter_to_target_box(entry)
            if enter_ok:
                rospy.loginfo("[Park] SUCCESS: parked by entry %s", entry["name"])
                self.stop_robot()
                rospy.sleep(0.3)
                # 5d. 停好后退出 box 一小段距禈
                if self.exit_after_success:
                    rospy.loginfo("[Park] Exit from target box")
                    self.exit_from_entry(entry)
                self.stop_robot()
                return True

            rospy.logwarn("[Park] Entry %s blocked/failed", entry["name"])
            self.stop_robot()
            rospy.sleep(0.3)

        # 所有入口都失败了
        rospy.logerr("[Park] FAILED: all entries failed")
        self.stop_robot()
        return False

    # =============================================================================
    # 简单导航：直接发 move_base 目标，60s 超时
    # 参数：x, y — 目标坐标，yaw_deg — 偏航角度数
    # 返回：True=成功到达，False=超时或失败
    # =============================================================================
    def _goto_simple(self, x, y, yaw_deg):
        yaw = math.radians(yaw_deg)  # 度数转弧度
        # 构造 MoveBaseGoal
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
        # 发送目标，绑定回调
        self.move_base.send_goal(goal, self._done_cb, self._active_cb, self._feedback_cb)
        # 阻塞等待结果，最多 60s
        result = self.move_base.wait_for_result(rospy.Duration(60))
        if not result:
            self.move_base.cancel_goal()
            rospy.loginfo("[Park] 简单导航超时")
            return False
        state = self.move_base.get_state()
        if state == GoalStatus.SUCCEEDED:
            rospy.loginfo("[Park] 简单导航成功")
            return True
        rospy.loginfo("[Park] 简单导航未成功")
        return False

    # =========================================================
    # 精停方法（从 auto_single_point_test 迁移）
    # =========================================================

    # =============================================================================
    # 激光扫描回调：更新 latest_scan
    # =============================================================================
    def scan_cb(self, msg):
        self.latest_scan = msg

    # =============================================================================
    # 尝试直接导航到目标中心（无障碍时用）
    # 返回：True=到位（或够近），False=失败
    # 说明：先调 move_base 跑 direct_center_timeout 秒，失败但距禈在容差内也接受
    # =============================================================================
    def try_direct_goal_center(self):
        rospy.loginfo("Try direct center: x=%.3f y=%.3f yaw=%.1f",
                       self.target_x, self.target_y, self.target_yaw_deg)
        # 发 move_base 目标
        ok = self.send_move_base_pose(self.target_x, self.target_y, self.target_yaw,
                                      self.direct_center_timeout)
        if ok:
            return True
        # move_base 失败但距禈够近也接受
        if self.is_robot_near_point(self.target_x, self.target_y, self.direct_center_tolerance):
            rospy.logwarn("Direct center failed but near. Accept.")
            self.move_base.cancel_all_goals()
            self.stop_robot()
            return True
        # 确实到不了
        self.move_base.cancel_all_goals()
        self.stop_robot()
        return False

    # =============================================================================
    # 发单个 move_base 目标并等待结果（不绑回调，阻塞等）
    # 参数：
    #   x, y — 目标坐标
    #   yaw_rad — 偏航角（弧度！不是度）
    #   timeout — 等结果的最长时间（秒）
    # 返回：True=SUCCEEDED，False=超时/失败/取消
    # =============================================================================
    def send_move_base_pose(self, x, y, yaw_rad, timeout):
        # 构造目标消息
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.map_frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.position.z = 0.0
        q = yaw_to_quat(yaw_rad)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        # 发送（不绑回调）
        self.move_base.send_goal(goal)
        # 阻塞等结果
        finished = self.move_base.wait_for_result(rospy.Duration(timeout))
        if not finished:
            rospy.logwarn("send_move_base_pose timeout")
            self.move_base.cancel_goal()
            return False
        state = self.move_base.get_state()
        return state == GoalStatus.SUCCEEDED

    # =============================================================================
    # 生成 4 个入口点（上下左右，距目标中心 entry_offset 米）
    # 返回：入口字典列表，每个入口含：
    #   name      — "left"/"right"/"up"/"down"
    #   entry_x/y — 入口坐标
    #   axis_x/y  — 入口→目标中心的方向单位向量（入库时沿此方向走）
    #   entry_yaw  — 入口朝向目标的角度（atan2 算的，面向目标中心）
    #   target_yaw — 目标点的期望偏航角
    # =============================================================================
    def generate_entries(self):
        tx = self.target_x
        ty = self.target_y
        d = self.entry_offset  # 偏移距禈，例如 0.34m
        # 四个方向入口的原始数据
        raw_entries = [
            # name   入口坐标        轴向(入口→目标)          目标偏航
            {"name": "right", "entry_x": tx + d, "entry_y": ty, "axis_x": -1.0, "axis_y": 0.0, "target_yaw": self.target_yaw},
            {"name": "left",  "entry_x": tx - d, "entry_y": ty, "axis_x": 1.0,  "axis_y": 0.0, "target_yaw": self.target_yaw},
            {"name": "up",    "entry_x": tx,     "entry_y": ty + d, "axis_x": 0.0,  "axis_y": -1.0, "target_yaw": self.target_yaw},
            {"name": "down",  "entry_x": tx,     "entry_y": ty - d, "axis_x": 0.0,  "axis_y": 1.0, "target_yaw": self.target_yaw},
        ]
        entries = []
        for e in raw_entries:
            # entry_yaw：从入口看向目标中心的角度 = atan2(ty-entry_y, tx-entry_x)
            e["entry_yaw"] = math.atan2(ty - e["entry_y"], tx - e["entry_x"])
            entries.append(e)
        return entries

    # =============================================================================
    # 按机器人当前位置距各入口的欧氏距离升序排列入口
    # 返回：排序后的 entries 列表
    # =============================================================================
    def sort_entries_by_robot_position(self, entries):
        pose = self.lookup_robot_pose()
        if pose is None:
            return entries  # 查不到位姿就直接返回原顺序
        rx, ry, _ = pose
        def score(e):
            dx = e["entry_x"] - rx
            dy = e["entry_y"] - ry
            return math.sqrt(dx * dx + dy * dy)
        return sorted(entries, key=score)

    # =============================================================================
    # 统计从 start→goal 的矩形走廊内有多少个激光点
    # 参数：
    #   points — map 系下的激光点列表 [(x,y), ...]
    #   start_x/y, goal_x/y — 走廊起点和终点
    #   width — 走廊宽度（矩形宽）
    # 返回：走廊内有效激光点数
    # 原理：
    #   把每个激光点投影到 start→goal 线段上，计算 along（沿线投影距禈）
    #   和 side（垂距）。只统计 0<along<length 且 side≤width/2 的点。
    #   起/终点附近有 ignore 距禈，排除入口和目标本身的障碍物。
    # =============================================================================
    def count_points_in_path_corridor(self, points, start_x, start_y, goal_x, goal_y, width):
        dx = goal_x - start_x
        dy = goal_y - start_y
        length = math.sqrt(dx * dx + dy * dy)  # 线段总长
        if length < 1e-4:
            return 0  # 起终点重合，退化
        half_width = width * 0.5  # 走廊半宽
        count = 0
        for mx, my in points:
            vx = mx - start_x
            vy = my - start_y
            # 向量投影：along = (v · direction) / length
            along = (vx * dx + vy * dy) / length
            # 垂距：side = |v × direction| / length
            side = abs((-vx * dy + vy * dx) / length)
            # 排除太靠近起点的点
            if along <= self.path_corridor_ignore_near_start:
                continue
            # 排除太靠近终点的点
            if along >= length - self.path_corridor_ignore_near_goal:
                continue
            # 在线段范围内且垂距在走廊内
            if 0.0 < along < length and side <= half_width:
                count += 1
        rospy.loginfo("走廊点数=%d (宽度=%.2fm, start→goal=%.2fm)", count, width, length)
        return count

    # =============================================================================
    # 判断机器人当前位置到目标中心的路径是否被激光点遮挡
    # 返回：True=路径上障碍物点数 ≥ threshold，即被挡
    # =============================================================================
    def is_current_path_to_target_blocked(self, points):
        pose = self.lookup_robot_pose()
        if pose is None:
            return False
        rx, ry, _ = pose
        count = self.count_points_in_path_corridor(
            points, rx, ry, self.target_x, self.target_y, self.current_path_width)
        return count >= self.current_path_min_points

    # =============================================================================
    # 圆形开孔检测：以目标点为圆心画圆环，统计四个方向的激光点数找开口
    # 参数：points — map 系下的激光点列表
    # 返回：字典 {
    #   "counts": {"left":n, "right":n, "up":n, "down":n},  # 各象限环内点数
    #   "ring_count": 环内总点数,
    #   "best_names": ["left", ...],  # 点数最少的象限（最可能是开口方向）
    #   "confident": True/False       # max-min ≥ opening_min_clear_diff 就是确信的
    # }
    # 象限划分：以目标为中心，0°±45°=right, 45°~135°=up, -45°~-135°=down, 其余=left
    # =============================================================================
    def detect_opening_by_circle(self, points):
        counts = {"left": 0, "right": 0, "up": 0, "down": 0}
        tx = self.target_x
        ty = self.target_y
        # 圆环内径 = 半径 - 半宽，外径 = 半径 + 半宽
        r_min = self.opening_detect_radius - self.opening_ring_width * 0.5
        r_max = self.opening_detect_radius + self.opening_ring_width * 0.5
        ring_count = 0
        for mx, my in points:
            dx = mx - tx
            dy = my - ty
            r = math.sqrt(dx * dx + dy * dy)
            # 不在环内跳过
            if r < r_min or r > r_max:
                continue
            ring_count += 1
            # 算该点在目标中心的哪个象限
            ang = math.atan2(dy, dx)          # [-π, π] 弧度
            deg = math.degrees(ang)           # 转度数方便判断
            if -45.0 <= deg <= 45.0:
                counts["right"] += 1
            elif 45.0 < deg < 135.0:
                counts["up"] += 1
            elif -135.0 < deg < -45.0:
                counts["down"] += 1
            else:
                counts["left"] += 1
        # 找最佳开口方向（点数最少的象限）
        min_count = min(counts.values())
        max_count = max(counts.values())
        best_names = []
        confident = False
        # 环内有数据且 max-min 差值够大才认为找到了明确开口
        if ring_count > 0 and (max_count - min_count) >= self.opening_min_clear_diff:
            confident = True
            for k in ["left", "right", "up", "down"]:
                if counts[k] <= min_count + 1:  # 容许 1 个点的浮动
                    best_names.append(k)
        rospy.logwarn("Opening circle: confident=%s ring=%d left=%d right=%d up=%d down=%d best=%s",
                       str(confident), ring_count, counts["left"], counts["right"],
                       counts["up"], counts["down"], ",".join(best_names))
        return {"counts": counts, "ring_count": ring_count, "best_names": best_names, "confident": confident}

    # =============================================================================
    # 入口智能评分排序（核心决策函数）
    # 参数：entries — generate_entries() 生成的 4 个入口
    # 返回：按 score 升序排列的入口列表（score 越小 = 越优先尝试）
    #
    # 评分因素（综合以下各项，每项加权得到一个总分）：
    #   1. 距机器人距离 — ×1.0 基础分
    #   2. 开孔检测 — 该方向环内点数 × opening_count_weight
    #      confident 时：最佳开口减分，非最佳加分
    #      不确定时：加 opening_unknown_penalty
    #   3. 路径走廊 — 有障碍物加分(不好)，无障碍减分(好)
    #   4. 侧面遮挡 — 该侧被挡加分(不好)
    #   5. 旧版走廊 — 有障碍加分(不好)
    #   6. 侧面开着且开口方向少 → 减分(更好)
    # =============================================================================
    def sort_entries_by_obstacle_score(self, entries):
        # 收集激光点云
        points = self.collect_scan_points_in_map()
        # 评估目标四个侧面是否有遮挡
        sides = self.evaluate_target_sides(points)
        # 圆形开孔检测（如果启用了）
        opening = {"counts": {"left": 0, "right": 0, "up": 0, "down": 0},
                   "ring_count": 0, "best_names": [], "confident": False}
        if self.enable_opening_circle_detect:
            opening = self.detect_opening_by_circle(points)
        # 取当前机器人位置
        pose = self.lookup_robot_pose()
        if pose is None:
            return self.sort_entries_by_robot_position(entries)
        rx, ry, _ = pose

        # 收集未遮挡的侧面名称
        open_names = []
        for k in ["left", "right", "up", "down"]:
            if not sides[k]["blocked"]:
                open_names.append(k)

        # 对每个入口计算综合得分
        for e in entries:
            # --- 基础分：距机器人的距离 ---
            dist = math.sqrt((e["entry_x"] - rx) ** 2 + (e["entry_y"] - ry) ** 2)

            # --- 各项辅助指标 ---
            side_blocked = sides.get(e["name"], {"blocked": False})["blocked"]
            side_count = sides.get(e["name"], {"count": 0})["count"]
            old_corridor_count = self.count_corridor_points(points, e)
            path_count = self.count_points_in_path_corridor(
                points, e["entry_x"], e["entry_y"],
                self.target_x, self.target_y, self.path_corridor_width)
            opening_count = opening["counts"].get(e["name"], 0)
            is_best_opening = e["name"] in opening["best_names"]

            # --- 综合评分 ---
            score = dist * 1.0

            # 开孔检测贡献
            if self.enable_opening_circle_detect:
                score += opening_count * self.opening_count_weight
                if opening["confident"]:
                    if is_best_opening:
                        score -= self.opening_best_bonus   # 最佳开口：大减分
                    else:
                        score += self.opening_not_best_penalty  # 非最佳：罚分
                else:
                    score += self.opening_unknown_penalty

            # 路径走廊检测
            if path_count >= self.path_corridor_min_points:
                # 走廊有障碍：惩罚
                score += 35.0 + path_count * 4.0
            else:
                # 走廊干净：奖励
                score -= 10.0

            # 侧面遮挡
            if side_blocked:
                score += 18.0 + side_count * 1.5

            # 旧版走廊
            if old_corridor_count >= self.corridor_min_points:
                score += 8.0 + old_corridor_count * 1.0

            # 侧面开着且开口方向 ≤ 2 时稍微奖励
            if (not side_blocked) and len(open_names) <= 2:
                score -= 5.0

            # 把打分详情存到入口字典里，供日志输出
            e["score"] = score
            e["path_count"] = path_count
            e["side_blocked"] = side_blocked
            e["opening_count"] = opening_count
            e["is_best_opening"] = is_best_opening

        # 按分数升序（分数越低越优先）
        return sorted(entries, key=lambda x: x.get("score", 999.0))

    # =============================================================================
    # 收集激光点云并转换到 map 坐标系
    # 返回：[(x1,y1), (x2,y2), ...] 最近 scan_memory_time 秒内所有有效激光点
    #
    # 实现细节：
    #   1. 取 latest_scan，通过 TF 查 laser_frame→map 的变换矩阵
    #   2. 每条射线：极坐标 (r,θ) → laser 系 (r*cosθ, r*sinθ) → map 系
    #   3. 只保留距目标 recognition_max_range 内的点（减少计算量）
    #   4. 存入 scan_memory 带时间戳，清理过期数据
    #   5. 合并记忆窗口内的所有点返回（多帧融合，避免一帧数据不够）
    # =============================================================================
    def collect_scan_points_in_map(self):
        now = rospy.Time.now()
        points = []
        if self.latest_scan is None:
            return points  # 还没收到激光数据
        scan = self.latest_scan
        try:
            # 查 laser_frame → map 的 TF 变换
            self.tf_listener.waitForTransform(
                self.map_frame, scan.header.frame_id, rospy.Time(0), rospy.Duration(0.3))
            trans, rot = self.tf_listener.lookupTransform(
                self.map_frame, scan.header.frame_id, rospy.Time(0))
            # 四元数 → 欧拉角，取 yaw
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            cos_yaw = math.cos(yaw)
            sin_yaw = math.sin(yaw)
            # 遍历每束激光
            for i, r in enumerate(scan.ranges):
                # 跳过无效值
                if math.isnan(r) or math.isinf(r):
                    continue
                if r <= scan.range_min or r >= scan.range_max:
                    continue
                # 极坐标 → laser 系直角坐标
                a = scan.angle_min + i * scan.angle_increment
                lx = r * math.cos(a)
                ly = r * math.sin(a)
                # laser 系 → map 系（二维旋转+平移）
                mx = trans[0] + cos_yaw * lx - sin_yaw * ly
                my = trans[1] + sin_yaw * lx + cos_yaw * ly
                # 距禈过滤：只保留目标附近的点
                dx = mx - self.target_x
                dy = my - self.target_y
                if math.sqrt(dx * dx + dy * dy) <= self.recognition_max_range:
                    points.append((mx, my))
            # 存入记忆
            self.scan_memory.append((now, points))
        except Exception as e:
            rospy.logwarn_throttle(1.0, "collect_scan_points_in_map failed: %s", str(e))

        # 清理过期记忆，合并有效数据
        new_memory = []
        combined = []
        for t, ps in self.scan_memory:
            if (now - t).to_sec() <= self.scan_memory_time:
                new_memory.append((t, ps))
                combined.extend(ps)
        self.scan_memory = new_memory

        rospy.loginfo_throttle(1.0, "目标附近激光点总数: %d (记忆帧数: %d)", len(combined), len(self.scan_memory))
        return combined

    # =============================================================================
    # 评估目标 box 四个侧面是否有障碍物
    # 参数：points — map 系激光点列表
    # 返回：{
    #   "left":  {"count": n, "blocked": n >= side_detect_min_points},
    #   "right": {...}, "up": {...}, "down": {...}
    # }
    #
    # 检测逻辑：
    #   目标 box = target_box_half_size 为半长的正方形
    #   每个侧面在 box 边缘外扩 side_detect_width 的矩形条带
    #   统计每个条带内的激光点数，≥阈值则该侧标记为 blocked
    # =============================================================================
    def evaluate_target_sides(self, points):
        tx = self.target_x
        ty = self.target_y
        h = self.target_box_half_size  # box 半长
        w = self.side_detect_width     # 检测条带宽度
        counts = {"left": 0, "right": 0, "up": 0, "down": 0}
        for mx, my in points:
            # 左侧条带：x 在 [tx-h-w, tx-h+w], y 在 [ty-h, ty+h]
            if (tx - h - w) <= mx <= (tx - h + w) and (ty - h) <= my <= (ty + h):
                counts["left"] += 1
            # 右侧条带：x 在 [tx+h-w, tx+h+w], y 在 [ty-h, ty+h]
            if (tx + h - w) <= mx <= (tx + h + w) and (ty - h) <= my <= (ty + h):
                counts["right"] += 1
            # 下侧条带：y 在 [ty-h-w, ty-h+w], x 在 [tx-h, tx+h]
            if (ty - h - w) <= my <= (ty - h + w) and (tx - h) <= mx <= (tx + h):
                counts["down"] += 1
            # 上侧条带：y 在 [ty+h-w, ty+h+w], x 在 [tx-h, tx+h]
            if (ty + h - w) <= my <= (ty + h + w) and (tx - h) <= mx <= (tx + h):
                counts["up"] += 1
        # 组装结果
        sides = {}
        for k in ["left", "right", "up", "down"]:
            sides[k] = {"count": counts[k], "blocked": counts[k] >= self.side_detect_min_points}
        return sides

    # =============================================================================
    # 判断目标区域是否开阔（四面都无遮挡）
    # 返回：True=开阔，可以直接导航到中心
    # =============================================================================
    def is_target_area_open(self, points):
        sides = self.evaluate_target_sides(points)
        blocked = [k for k, v in sides.items() if v["blocked"]]
        return len(blocked) == 0

    # =============================================================================
    # 旧版走廊检测：统计从入口到目标中心的矩形区域内激光点数
    # 参数：
    #   points — map 系激光点列表
    #   entry — 入口字典（用 entry_x/y 和 name 判断方向）
    # 返回：走廊内激光点数
    # 说明：left/right 入口用水平矩形，up/down 入口用垂直矩形
    # =============================================================================
    def count_corridor_points(self, points, entry):
        tx = self.target_x
        ty = self.target_y
        ex = entry["entry_x"]
        ey = entry["entry_y"]
        half_w = self.corridor_width * 0.5
        count = 0
        if entry["name"] in ["left", "right"]:
            # 水平入口：矩形从 ex→tx 水平延伸，ty 上下各 half_w
            xmin = min(ex, tx)
            xmax = max(ex, tx)
            ymin = ty - half_w
            ymax = ty + half_w
            for mx, my in points:
                if xmin <= mx <= xmax and ymin <= my <= ymax:
                    count += 1
        elif entry["name"] in ["up", "down"]:
            # 垂直入口：矩形从 ey→ty 垂直延伸，tx 左右各 half_w
            ymin = min(ey, ty)
            ymax = max(ey, ty)
            xmin = tx - half_w
            xmax = tx + half_w
            for mx, my in points:
                if xmin <= mx <= xmax and ymin <= my <= ymax:
                    count += 1
        return count

    # =============================================================================
    # 导航到入口点
    # 参数：entry — 入口字典
    # 返回：True=到达入口附近，False=彻底失败
    #
    # 策略：
    #   1. 先尝试 move_base 导航到入口坐标 (entry_x, entry_y)
    #   2. 成功 → True
    #   3. 失败但距禈够近 → True
    #   4. 失败但距禈在直驱范围内 → 降级到 direct_drive_to_entry
    #   5. 距禈太远 → False
    # =============================================================================
    def goto_entry(self, entry):
        x = entry["entry_x"]
        y = entry["entry_y"]
        yaw = entry["entry_yaw"]
        # 构造 move_base 目标
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = self.map_frame
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.position.z = 0.0
        q = yaw_to_quat(yaw)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal)
        # 等 nav_timeout 秒
        finished = self.move_base.wait_for_result(rospy.Duration(self.nav_timeout))
        if finished:
            state = self.move_base.get_state()
            if state == GoalStatus.SUCCEEDED:
                return True  # move_base 成功到达
            # 失败了但距禈在容差内
            if self.is_robot_near_point(x, y, self.entry_reached_tolerance):
                self.move_base.cancel_goal()
                self.stop_robot()
                return True
            # 失败，检查距禈是否在直驱范围内
            dist = self.distance_to_point(x, y)
            if dist is None:
                return False
            if dist > self.direct_entry_start_max_dist:
                # 太远了，直驱也够不着
                self.move_base.cancel_goal()
                self.stop_robot()
                return False
            # 距禈在直驱范围内，降级到 P 控制直驱
            self.move_base.cancel_goal()
            self.stop_robot()
            return self.direct_drive_to_entry(x, y)
        # move_base 超时
        self.move_base.cancel_goal()
        self.stop_robot()
        if self.is_robot_near_point(x, y, self.entry_reached_tolerance):
            return True
        dist = self.distance_to_point(x, y)
        if dist is None:
            return False
        if dist > self.direct_entry_start_max_dist:
            return False
        return self.direct_drive_to_entry(x, y)

    # =============================================================================
    # P 控制直驱入口（move_base 失败后的降级方案，不经过全局规划）
    # 参数：x, y — 入口坐标
    # 返回：True=到达，False=阻塞/超时/失败
    #
    # 控制逻辑（20Hz 循环）：
    #   vx_map = kp * (entry_x - robot_x)     # P 控制
    #   vy_map = kp * (entry_y - robot_y)
    #   限速 → 转到 base 系 → 激光安全过滤 → 发送
    #
    # 中止条件：
    #   - 距禈 < direct_entry_tolerance → 成功
    #   - 连续被激光阻塞 direct_block_max_count 帧 → 后退并返回 False
    #   - 连续无进展 direct_no_progress_max_count 帧 → 后退并返回 False
    #   - 超时 direct_entry_timeout → 距禈在 1.4 倍容差内接受，否则失败
    #   - 距禈 > direct_entry_start_max_dist+0.25 → 越走越远，失败
    # =============================================================================
    def direct_drive_to_entry(self, x, y):
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)  # 20Hz 控制循环
        block_count = 0        # 连续阻塞帧计数
        last_dist = None       # 上一帧距禈，用于无进展检测
        no_progress_count = 0  # 连续无进展帧计数
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.stop_robot()
                rate.sleep()
                continue
            rx, ry, ryaw = pose
            # 算到入口的向量和距禈
            ex_map = x - rx
            ey_map = y - ry
            dist = math.sqrt(ex_map * ex_map + ey_map * ey_map)
            elapsed = (rospy.Time.now() - start_time).to_sec()

            # 条件 1：距禈在容差内 → 成功
            if dist < self.direct_entry_tolerance:
                self.stop_robot()
                return True

            # 条件 2：超时，距禈在 1.4 倍容差内接受
            if elapsed > self.direct_entry_timeout:
                self.stop_robot()
                if dist < self.direct_entry_tolerance * 1.4:
                    return True
                return False

            # 条件 3：越走越远
            if dist > self.direct_entry_start_max_dist + 0.25:
                self.stop_robot()
                return False

            # P 控制：速度 = 增益 × 误差
            vx_map = self.direct_entry_kp * ex_map
            vy_map = self.direct_entry_kp * ey_map
            # 限幅最高速
            speed = math.sqrt(vx_map * vx_map + vy_map * vy_map)
            if speed > self.direct_entry_max_v:
                scale = self.direct_entry_max_v / speed
                vx_map *= scale
                vy_map *= scale
            # map 系 → base_link 系
            cmd_raw = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)
            cmd_raw.angular.z = 0.0  # 直驱阶段不转，纯平移
            # 激光安全过滤
            cmd = self.apply_laser_safety(cmd_raw)

            # 阻塞检测：速度被激光归零且某个方向被挡
            blocked_now = (
                abs(cmd.linear.x) < 1e-4 and abs(cmd.linear.y) < 1e-4 and
                (self.last_block_front or self.last_block_left or
                 self.last_block_right or self.last_block_any))
            if blocked_now:
                block_count += 1
                if block_count >= self.direct_block_max_count:
                    self.backoff_from_obstacle()
                    return False
            else:
                block_count = 0

            # 无进展检测（2.5s 后开始检测）
            if elapsed > 2.5 and last_dist is not None:
                if abs(last_dist - dist) < 0.003:
                    no_progress_count += 1
                else:
                    no_progress_count = 0
                if no_progress_count >= self.direct_no_progress_max_count:
                    self.backoff_from_obstacle()
                    return False
            last_dist = dist

            # 发送速度命令
            self.publish_cmd(cmd)
            rate.sleep()
        return False

    # =============================================================================
    # 后退避障脱困
    # 根据 last_block_* 标志选择后退/侧移方向，以 backoff_speed 速度
    # 执行 backoff_time 秒，然后停车
    # =============================================================================
    def backoff_from_obstacle(self):
        rospy.logwarn("Escape: front=%s left=%s right=%s any=%s time=%.2f speed=%.3f",
                       str(self.last_block_front), str(self.last_block_left),
                       str(self.last_block_right), str(self.last_block_any),
                       self.backoff_time, self.backoff_speed)
        cmd = Twist()
        # 根据被挡方向决定后退方向
        if self.last_block_front or self.last_block_any:
            cmd.linear.x = -abs(self.backoff_speed)  # 前/任意方向被挡 → 后退
        if self.last_block_right:
            cmd.linear.y = abs(self.backoff_speed)   # 右被挡 → 左移
        if self.last_block_left:
            cmd.linear.y = -abs(self.backoff_speed)  # 左被挡 → 右移
        # 兜底：没有任何方向标志也后退
        if abs(cmd.linear.x) < 1e-5 and abs(cmd.linear.y) < 1e-5:
            cmd.linear.x = -abs(self.backoff_speed)
        cmd.angular.z = 0.0
        # 持续发 backoff_time 秒
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            if (rospy.Time.now() - start_time).to_sec() > self.backoff_time:
                break
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot()
        rospy.sleep(0.2)

    # =============================================================================
    # 原地旋转对准目标偏航角（P 控制）
    # 参数：target_yaw — 目标偏航角（弧度）
    # 返回：True=对准成功，False=超时且偏差大于宽松阈值
    #
    # 控制：wz = clamp(kp_yaw * err, ±max_align_wz)
    # 连续 6 帧误差在 yaw_tolerance 内 → 成功
    # 超时 align_timeout → 误差 < align_accept_yaw_error 接受，否则失败
    # =============================================================================
    def align_to_yaw(self, target_yaw):
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)  # 20Hz
        stable_count = 0       # 连续稳定帧计数
        required_stable_count = 4  # 需连续 4 帧稳定才算成功
        last_err = None        # 上一帧误差，用于 D 项阻尼
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.stop_robot()
                rate.sleep()
                continue
            _, _, yaw = pose
            # 归一化角度误差
            err = normalize_angle(target_yaw - yaw)
            elapsed = (rospy.Time.now() - start_time).to_sec()

            # 超时判断
            if elapsed > self.align_timeout:
                self.stop_robot()
                if abs(err) < self.align_accept_yaw_error:
                    return True  # 差一点也可以接受
                return False

            # 误差在容差内 → 稳定计数+1，停车等待
            if abs(err) < self.yaw_tolerance:
                stable_count += 1
                self.stop_robot()
                if stable_count >= required_stable_count:
                    return True
                rate.sleep()
                continue

            # 误差不够小，重置稳定计数，发角速度命令
            stable_count = 0
            cmd = Twist()
            # PD 控制：P 项 + D 项（误差变化率阻尼）
            wz = self.kp_yaw * err
            if last_err is not None:
                wz += self.kd_yaw * (err - last_err)
            last_err = err
            cmd.angular.z = self.clamp(wz, -self.max_align_wz, self.max_align_wz)
            # 极小角速度置零（防抖）
            if abs(cmd.angular.z) < 0.015:
                cmd.angular.z = 0.0
            self.publish_cmd(cmd)
            rate.sleep()
        return False

    # =============================================================================
    # 获取当前偏航与目标偏航的归一化误差
    # 返回：弧度误差值，TF 失败返回 None
    # =============================================================================
    def get_yaw_error(self, target_yaw):
        pose = self.lookup_robot_pose()
        if pose is None:
            return None
        _, _, yaw = pose
        return normalize_angle(target_yaw - yaw)

    # =============================================================================
    # 判定"顶着障碍物停车"是否可接受
    # 参数：
    #   dist — 当前位置到停车目标的距禈
    #   yaw_err — 偏航角误差
    #   enter_travel — 入库阶段已走过的距禈
    # 返回：True=可以接受（当满足以下条件时）
    #
    # 三个条件必须同时满足：
    #   1. 距禈 ≤ obstacle_park_accept_dist 或已走过 ≥ obstacle_park_enter_travel_min
    #   2. 偏航误差 ≤ obstacle_park_yaw_tolerance
    #   3. 前方最小距禈在 [obstacle_park_front_min, obstacle_park_front_max] 区间内
    #      （说明前方确实有 L 型挡板，不是撞墙了）
    # =============================================================================
    def is_obstacle_parking_good_enough(self, dist, yaw_err, enter_travel=0.0):
        # 获取前方扇区（-15°~15°前 + 15°~55°左前 + -55°~-15°右前）的最小距禈
        front = self.get_sector_min_range(-15, 15)
        left_front = self.get_sector_min_range(15, 55)
        right_front = self.get_sector_min_range(-55, -15)
        front_danger = min(front, left_front, right_front)

        yaw_ok = abs(yaw_err) <= self.obstacle_park_yaw_tolerance
        front_ok = self.obstacle_park_front_min <= front_danger <= self.obstacle_park_front_max

        # 条件 1+2+3
        if dist <= self.obstacle_park_accept_dist and yaw_ok and front_ok:
            return True
        # 或：已走够入库距禈 + 偏航 OK + 前方距禈 OK
        if enter_travel >= self.obstacle_park_enter_travel_min and yaw_ok and front_ok:
            return True
        return False

    # =============================================================================
    # 沿入口轴向入库到目标 box 内（核心精停入库控制）
    # 参数：entry — 入口字典（主要用 axis_x/y 方向向量和 target_yaw）
    # 返回：True=成功停入，False=阻塞/超时/失败
    #
    # 控制策略（20Hz）：
    #   1. 只沿入口轴向分量前进（progress = ex*axis_x + ey*axis_y），progress≤0 就停
    #   2. 三段变速：距禈 < precise_dist → 最慢, < slow_dist → 慢, 否则全速
    #   3. 角速度 P 控制保持偏航
    #   4. 成功判定：xy 和 yaw 都在容差内连续 5 帧
    #   5. 障碍物停车：前方有挡板 + 角度 OK → 也算停好
    #   6. 阻塞检测：cmd 被激光归零连续 max_block_count 帧 → 判定/后退
    # =============================================================================
    def enter_to_target_box(self, entry):
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)  # 20Hz
        stable_count = 0       # 连续满足精度帧计数
        required_stable_count = 5  # 需连续 5 帧
        block_count = 0        # 连续阻塞帧计数

        # 入口方向向量（指向目标中心）
        axis_x = entry["axis_x"]
        axis_y = entry["axis_y"]
        target_yaw = entry["target_yaw"]
        # 实际停车点：目标中心再往入口方向深入 park_deep_offset
        park_x = self.target_x + axis_x * self.park_deep_offset
        park_y = self.target_y + axis_y * self.park_deep_offset

        # 记录入库起始位置，用于计算已走过距禈
        start_pose = self.lookup_robot_pose()
        if start_pose is None:
            enter_start_x = None
            enter_start_y = None
        else:
            enter_start_x = start_pose[0]
            enter_start_y = start_pose[1]

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.stop_robot()
                rate.sleep()
                continue
            rx, ry, ryaw = pose

            # 到停车点的误差
            ex_map = park_x - rx
            ey_map = park_y - ry
            dist = math.sqrt(ex_map * ex_map + ey_map * ey_map)
            yaw_err = normalize_angle(target_yaw - ryaw)

            # 已走过距禈
            if enter_start_x is None:
                enter_travel = 0.0
            else:
                enter_travel = math.sqrt((rx - enter_start_x) ** 2 + (ry - enter_start_y) ** 2)

            elapsed = (rospy.Time.now() - start_time).to_sec()

            # 超时兜底
            if elapsed > self.enter_timeout:
                self.stop_robot()
                # 距禈和偏航接近就接受
                if dist < self.xy_tolerance * 1.5 and abs(yaw_err) < self.yaw_tolerance:
                    return True
                # 障碍物停车也可接受
                if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel):
                    return True
                return False

            # 条件：距禈和偏航都在容差内 → 稳定计数+1
            if dist < self.xy_tolerance and abs(yaw_err) < self.yaw_tolerance:
                stable_count += 1
                self.stop_robot()
                if stable_count >= required_stable_count:
                    return True
                rate.sleep()
                continue

            # 条件：障碍物停车满足 → 稳定计数+1
            if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel):
                stable_count += 1
                self.stop_robot()
                if stable_count >= required_stable_count:
                    return True
                rate.sleep()
                continue

            stable_count = 0

            # 沿轴向的进度分量：正 = 在往目标走，负 = 走过头了
            progress = ex_map * axis_x + ey_map * axis_y
            # 横向误差（2D 叉积，正 = 机器人在轴线左侧）
            lateral_err = axis_x * ey_map - axis_y * ex_map

            if progress <= 0.0 and dist < self.xy_tolerance * 1.5:
                self.stop_robot()
                return True

            # 三段速度控制
            max_v = self.max_enter_v
            if dist < self.precise_dist:
                max_v = min(max_v, self.precise_v)
            elif dist < self.slow_dist:
                max_v = min(max_v, self.slow_v)

            # 轴向 P 控制（允许微幅后退纠正 overshoot）
            if progress > 0:
                axial_speed = self.kp_enter * progress
                axial_speed = max(0.0, min(axial_speed, max_v))
            else:
                axial_speed = max(-max_v * 0.4, self.kp_enter * progress)
            if abs(axial_speed) < self.min_v:
                axial_speed = 0.0

            # 横向 P 控制（纠正侧向漂移）
            v_lat = self.kp_enter * lateral_err
            lateral_max = max_v * 0.5
            v_lat = self.clamp(v_lat, -lateral_max, lateral_max)
            if abs(v_lat) < self.min_v:
                v_lat = 0.0

            # map 系速度 = 轴向分量 + 横向分量
            vx_map = axis_x * axial_speed + (-axis_y) * v_lat
            vy_map = axis_y * axial_speed + axis_x * v_lat

            # 转 base 系 + 加偏航控制
            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)
            cmd.angular.z = self.clamp(self.kp_enter_yaw * yaw_err, -self.max_enter_wz, self.max_enter_wz)
            if abs(cmd.angular.z) < 0.012:
                cmd.angular.z = 0.0

            # 激光安全过滤
            cmd = self.apply_laser_safety(cmd)

            # 阻塞检测
            blocked_now = (abs(cmd.linear.x) < 1e-4 and abs(cmd.linear.y) < 1e-4)

            # 前方被挡的特殊处理
            if self.last_block_front:
                # 检查是否满足障碍物停车条件
                if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel):
                    stable_count += 1
                    self.stop_robot()
                    if stable_count >= required_stable_count:
                        return True
                    rate.sleep()
                    continue
                # 距禈还远但被挡了 → 算阻塞
                if dist > 0.25:
                    blocked_now = True

            if blocked_now:
                block_count += 1
                if block_count >= self.max_block_count:
                    # 连续阻塞超限，再最后检查一次是否满足停车条件
                    if self.is_obstacle_parking_good_enough(dist, yaw_err, enter_travel):
                        self.stop_robot()
                        return True
                    # 确实被挡住了，后退脱困
                    self.backoff_from_obstacle()
                    return False
            else:
                block_count = 0

            self.publish_cmd(cmd)
            rate.sleep()
        return False

    # =============================================================================
    # 入库完成后沿入口反方向退出一段距禈
    # 参数：entry — 入口字典（用 axis_x/y 确定退出方向）
    # 返回：True=退出到位，False=超时
    #
    # 逻辑：以 exit_speed 速度沿 -axis 方向移动 exit_distance 米
    #       退出阶段有独立的激光安全过滤（检测后方）
    # =============================================================================
    def exit_from_entry(self, entry):
        axis_x = entry["axis_x"]
        axis_y = entry["axis_y"]
        # 记录起始位置
        start_pose = self.lookup_robot_pose()
        if start_pose is None:
            return False
        sx, sy, _ = start_pose
        rate = rospy.Rate(20)  # 20Hz
        start_time = rospy.Time.now()
        # 最大超时 = max(4秒, 距禈/速度 + 4秒缓冲)
        max_time = max(4.0, self.exit_distance / max(0.01, self.exit_speed) + 4.0)
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.stop_robot()
                rate.sleep()
                continue
            rx, ry, ryaw = pose
            # 已移动距禈
            moved = math.sqrt((rx - sx) ** 2 + (ry - sy) ** 2)
            if moved >= self.exit_distance:
                self.stop_robot()
                return True
            if (rospy.Time.now() - start_time).to_sec() > max_time:
                self.stop_robot()
                return False
            # 速度：入口反方向
            vx_map = -axis_x * self.exit_speed
            vy_map = -axis_y * self.exit_speed
            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)
            cmd.angular.z = 0.0  # 退出时不转
            # 退出专用安全过滤（含后方检测）
            cmd = self.apply_exit_laser_safety(cmd)
            self.publish_cmd(cmd)
            rate.sleep()
        return False

    # =============================================================================
    # map 坐标系速度 → base_link 坐标系速度
    # 参数：vx_map, vy_map — map 系线速度，yaw — 机器人当前偏航角
    # 返回：base_link 系 Twist（只设 linear.x/y，angular 为 0）
    #
    # 公式：标准二维旋转
    #   vx_base =  cos(yaw)*vx_map + sin(yaw)*vy_map
    #   vy_base = -sin(yaw)*vx_map + cos(yaw)*vy_map
    # =============================================================================
    def map_velocity_to_base_cmd(self, vx_map, vy_map, yaw):
        cmd = Twist()
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        cmd.linear.x = cos_yaw * vx_map + sin_yaw * vy_map
        cmd.linear.y = -sin_yaw * vx_map + cos_yaw * vy_map
        cmd.angular.z = 0.0
        return cmd

    # =============================================================================
    # cmd_vel 加速度平滑限幅
    # 参数：cmd — 期望的 Twist 命令
    # 返回：平滑后的 Twist
    #
    # 限制每个分量的变化率不超过 max_acc_* × dt
    # dt > 0.5s（如刚启动）回退到 0.05s 防止跳变
    # =============================================================================
    def smooth_cmd(self, cmd):
        if not self.enable_cmd_smoothing:
            return cmd  # 开关关闭，原样返回
        now = rospy.Time.now()
        dt = (now - self.last_cmd_time).to_sec()
        # 时间间隔异常时用默认值
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05
        out = Twist()
        # 三个分量各自限幅
        out.linear.x = self.limit_delta(cmd.linear.x, self.last_cmd.linear.x, self.max_acc_x * dt)
        out.linear.y = self.limit_delta(cmd.linear.y, self.last_cmd.linear.y, self.max_acc_y * dt)
        out.angular.z = self.limit_delta(cmd.angular.z, self.last_cmd.angular.z, self.max_acc_wz * dt)
        # 记录当前命令供下一帧使用
        self.last_cmd = out
        self.last_cmd_time = now
        return out

    # =============================================================================
    # 发布 cmd_vel（先平滑再发）
    # =============================================================================
    def publish_cmd(self, cmd):
        cmd = self.smooth_cmd(cmd)
        self.cmd_pub.publish(cmd)

    # =============================================================================
    # 激光安全过滤（入库/直驱阶段用）
    # 参数：cmd — 期望的 Twist 命令（base_link 系）
    # 返回：安全过滤后的 Twist
    #
    # 检测 5 个扇区的最小距禈：
    #   front:       -15° ~ 15°
    #   left_front:   15° ~ 55°
    #   right_front: -55° ~ -15°
    #   left_side:    55° ~ 125°
    #   right_side: -125° ~ -55°
    #
    # 安全规则（优先级从高到低）：
    #   1. any < any_stop_dist        → 全停
    #   2. vx>0 且 front < front_stop_dist  → vx=0, 标记 last_block_front
    #   3. vx>0 且 front < front_slow_dist  → vx 限幅到 front_slow_v
    #   4. vy>0 且 left_danger < side_stop_dist → vy=0, 标记 last_block_left
    #   5. vy<0 且 right_danger < side_stop_dist → vy=0, 标记 last_block_right
    #   6. vx, vy < min_v → 置零
    # =============================================================================
    def apply_laser_safety(self, cmd):
        # 取各扇区最小距禈
        front = self.get_sector_min_range(-15, 15)
        left_front = self.get_sector_min_range(15, 55)
        right_front = self.get_sector_min_range(-55, -15)
        left_side = self.get_sector_min_range(55, 125)
        right_side = self.get_sector_min_range(-125, -55)

        # 合并危险区域
        front_danger = min(front, left_front, right_front)
        left_danger = min(left_front, left_side)
        right_danger = min(right_front, right_side)
        nearest = min(front_danger, left_side, right_side)

        # 重置阻塞标志
        self.last_block_front = False
        self.last_block_left = False
        self.last_block_right = False
        self.last_block_any = False

        # Rule 1：任意方向有物体太近 → 全停
        if nearest < self.any_stop_dist:
            self.last_block_any = True
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            return cmd

        # Rule 2-3：前向安全检查
        if cmd.linear.x > 0.0:
            if front_danger < self.front_stop_dist:
                # 太近，急停
                self.last_block_front = True
                cmd.linear.x = 0.0
            elif front_danger < self.front_slow_dist:
                # 有点近，减速
                cmd.linear.x = min(cmd.linear.x, self.front_slow_v)

        # Rule 4：左侧安全检查
        if cmd.linear.y > 0.0:
            if left_danger < self.side_stop_dist:
                self.last_block_left = True
                cmd.linear.y = 0.0

        # Rule 5：右侧安全检查
        if cmd.linear.y < 0.0:
            if right_danger < self.side_stop_dist:
                self.last_block_right = True
                cmd.linear.y = 0.0

        # 额外：前向有物且 vx 不是纯前进
        if front_danger < self.front_stop_dist and abs(cmd.linear.x) > 0.0:
            self.last_block_front = True
            cmd.linear.x = 0.0

        # 小速度置零
        if abs(cmd.linear.x) < self.min_v:
            cmd.linear.x = 0.0
        if abs(cmd.linear.y) < self.min_v:
            cmd.linear.y = 0.0

        return cmd

    # =============================================================================
    # 退出阶段专用激光安全过滤
    # 与 apply_laser_safety 的区别：
    #   1. 增加了后方扇区检测（160°~180° + -180°~-160°）
    #   2. 没有前向减速档（只急停）
    #   3. 速度命令只有 linear.x（退出只沿轴向后移）
    # 原因：退出时机器人向后运动，需要检测后方障碍
    # =============================================================================
    def apply_exit_laser_safety(self, cmd):
        # 前、后、左、右四个方向
        front = self.get_sector_min_range(-15, 15)
        # 后方：160°~180° 和 -180°~-160° 的最小值
        rear = min(self.get_sector_min_range(160, 180), self.get_sector_min_range(-180, -160))
        left_side = self.get_sector_min_range(55, 125)
        right_side = self.get_sector_min_range(-125, -55)
        nearest = min(front, rear, left_side, right_side)

        # Rule 1：任意方向太近 → 全停
        if nearest < self.any_stop_dist:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            return cmd

        # 前进时检测前方
        if cmd.linear.x > 0.0 and front < self.front_stop_dist:
            cmd.linear.x = 0.0
        # 后退时检测后方
        if cmd.linear.x < 0.0 and rear < self.front_stop_dist:
            cmd.linear.x = 0.0

        # 侧向检测
        if cmd.linear.y > 0.0 and left_side < self.side_stop_dist:
            cmd.linear.y = 0.0
        if cmd.linear.y < 0.0 and right_side < self.side_stop_dist:
            cmd.linear.y = 0.0

        # 小速度置零
        if abs(cmd.linear.x) < self.min_v:
            cmd.linear.x = 0.0
        if abs(cmd.linear.y) < self.min_v:
            cmd.linear.y = 0.0
        cmd.angular.z = 0.0  # 退出阶段不转
        return cmd

    # =============================================================================
    # 通过 TF 查询机器人当前在 map 系中的位姿
    # 返回：(x, y, yaw) 元组，TF 失败返回 None
    # 等 0.5s 超时，找不到变换就放弃
    # =============================================================================
    def lookup_robot_pose(self):
        try:
            # 等 map→base_footprint 的 TF 变换可用
            self.tf_listener.waitForTransform(
                self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(0.5))
            # 查最新变换
            trans, rot = self.tf_listener.lookupTransform(
                self.map_frame, self.base_frame, rospy.Time(0))
            # 四元数 → 欧拉角
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            return trans[0], trans[1], yaw
        except Exception as e:
            rospy.logwarn_throttle(1.0, "TF lookup failed: %s", str(e))
            return None

    # =============================================================================
    # 计算机器人当前位置到目标点的欧氏距禈
    # 返回：距禈值，TF 失败返回 None
    # =============================================================================
    def distance_to_point(self, x, y):
        pose = self.lookup_robot_pose()
        if pose is None:
            return None
        rx, ry, _ = pose
        return math.sqrt((x - rx) ** 2 + (y - ry) ** 2)

    # =============================================================================
    # 判断机器人是否在目标点 tolerance 范围内
    # =============================================================================
    def is_robot_near_point(self, x, y, tolerance):
        dist = self.distance_to_point(x, y)
        if dist is None:
            return False
        return dist < tolerance

    # =============================================================================
    # 获取激光扫描在指定角度扇区内的最小测距值
    # 参数：deg_min, deg_max — 角度范围（度数），顺序无所谓会自动排序
    # 返回：扇区内最小距禈（米），无有效数据返回 inf
    # =============================================================================
    def get_sector_min_range(self, deg_min, deg_max):
        if self.latest_scan is None:
            return float("inf")  # 还没收到激光数据
        msg = self.latest_scan
        if msg.angle_increment == 0.0:
            return float("inf")  # 激光参数异常，放弃
        # 度数 → 弧度
        a0 = math.radians(deg_min)
        a1 = math.radians(deg_max)
        # 确保 a0 ≤ a1
        if a0 > a1:
            a0, a1 = a1, a0
        rmin = float("inf")
        # 遍历所有射线，在角度范围内的取最小值
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            a = msg.angle_min + i * msg.angle_increment
            if a0 <= a <= a1:
                if r < rmin:
                    rmin = r
        return rmin

    # =============================================================================
    # 急停：发 8 帧零速度 Twist（约 0.24s），同时重置平滑器状态
    # 说明：多发几帧 + 重置 last_cmd 确保机器人确实停下
    #       （如果只发一帧可能丢包，或平滑器把残余速度带过来）
    # =============================================================================
    def stop_robot(self):
        cmd = Twist()  # 全零
        self.last_cmd = Twist()
        self.last_cmd_time = rospy.Time.now()
        # 连发 8 帧，每帧间隔 0.03s，总共约 0.24s
        for _ in range(8):
            self.cmd_pub.publish(cmd)
            rospy.sleep(0.03)

    # =============================================================================
    # 静态工具：数值限幅
    # v < vmin → vmin, v > vmax → vmax, 否则原值
    # =============================================================================
    @staticmethod
    def clamp(v, vmin, vmax):
        return max(vmin, min(vmax, v))

    # =============================================================================
    # 静态工具：增量限幅（用于加速度限制）
    # target 与 current 的差不超过 max_delta
    # 即 target 在 [current-max_delta, current+max_delta] 区间内
    # =============================================================================
    @staticmethod
    def limit_delta(target, current, max_delta):
        if target > current + max_delta:
            return current + max_delta
        if target < current - max_delta:
            return current - max_delta
        return target


# =============================================================================
# 主入口
# =============================================================================
if __name__ == "__main__":
    # 初始化 ROS 节点（anonymous=True 允许多实例，节点名后加随机后缀）
    rospy.init_node('navigation_demo', anonymous=True)

    # ---- 从参数服务器加载目标点列表 ----
    # 三个参数都是逗号分隔的字符串，长度必须一致
    goalListX = rospy.get_param('~goalListX', '2.0, 2.0')
    goalListY = rospy.get_param('~goalListY', '2.0, 4.0')
    goalListYaw = rospy.get_param('~goalListYaw', '0, 90.0')

    # 解析逗号分隔字符串为列表的辅助函数
    def parse_param(s):
        return [x.strip() for x in s.split(',') if x.strip()]

    x_list = parse_param(goalListX)
    y_list = parse_param(goalListY)
    yaw_list = parse_param(goalListYaw)

    # 长度校验
    if len(x_list) != len(y_list) or len(x_list) != len(yaw_list):
        rospy.logerr("目标点参数长度不匹配！X:%d, Y:%d, Yaw:%d",
                      len(x_list), len(y_list), len(yaw_list))
        sys.exit(1)

    # 字符串 → 浮点数，组装为 goals 列表: [[x,y,yaw], [x,y,yaw], ...]
    try:
        goals = [
            [float(x), float(y), float(yaw)]
            for x, y, yaw in zip(x_list, y_list, yaw_list)
        ]
    except ValueError as e:
        rospy.logerr("参数转换浮点数失败：%s", str(e))
        sys.exit(1)

    # ---- 等待用户输入 1 开始比赛 ----
    print('请输入1开始比赛...')
    r = rospy.Rate(1)  # 1Hz 用于等待循环
    navi = navigation_demo()  # 初始化导航对象

    # 等 IMU 稳定后再设位姿
    navi._wait_imu_ready(timeout=30.0, stable_time=3.0)
    navi.set_pose()

    # 阻塞等用户在终端输入 "1"
    while not rospy.is_shutdown():
        user_input = raw_input("请输入1开始比赛: ")
        if user_input == '1':
            rospy.loginfo("输入1，开始唤醒语音识别...")
            break

    # 发语音唤醒指令（连发两次）
    navi.publish_audio()

    # ---- 等语音唤醒或超时 ----
    rospy.loginfo("等待语音识别结果 (最多等待20秒)...")
    wait_timeout = 20.0
    start_time = rospy.Time.now()

    while not rospy.is_shutdown():
        if navi.start_flag:
            rospy.loginfo("语音唤醒成功，开始执行任务！")
            navi.tts_client("比赛开始")
            break
        if (rospy.Time.now() - start_time).to_sec() > wait_timeout:
            rospy.logwarn("语音识别超时，直接开始执行任务！")
            navi.tts_client("比赛开始")
            break
        r.sleep()

    # ---- 阶段一：访问线索点（index 9, 10, 11, 12） ----
    # 在每个线索点：精停 → OCR 拍照识别数学题 → LLM 求解 → 存答案
    math_points = [9, 10, 11, 12]
    llm_answers = []  # 收集 LLM 答案

    for point in math_points:
        rospy.loginfo("前往线索点%d获取数学题...", point)
        # 精停到线索点
        navi.park_at_point(goals[point][0], goals[point][1], goals[point][2],
                           enable_precise=True)
        rospy.sleep(1)
        # 触发 OCR 功能（通过 param 通知其他节点）
        rospy.set_param('/ocr_det', 1)
        rospy.sleep(1)
        # 拍照+OCR 识别
        ocr_result = navi.call_ocr_detection_service()
        rospy.loginfo("线索点%d OCR结果: %s", point, ocr_result)
        if ocr_result:
            # LLM 求解数学题
            llm_result = navi.llm_client(ocr_result)
            rospy.loginfo("线索点%d LLM答案: %s", point, llm_result)
            try:
                llm_int = int(llm_result)
                # 检查答案是否在映射表中
                if llm_int in llm_to_point_mapping:
                    navi.tts_client("获取线索{}号".format(llm_int))
                    llm_answers.append(llm_result)
                else:
                    rospy.logwarn("LLM答案 %d 不在映射表中", llm_int)
                    navi.tts_client("线索识别失败")
            except ValueError:
                rospy.logwarn("LLM结果转换失败")
                navi.tts_client("线索识别失败")

    rospy.loginfo("所有数学题答案: %s", llm_answers)

    # ---- 阶段二：按答案顺序去任务点 ----
    for i, answer in enumerate(llm_answers):
        try:
            llm_result = int(answer)
            if llm_result in llm_to_point_mapping:
                # 答案映射到目标点编号
                target_point = llm_to_point_mapping[llm_result]
                rospy.loginfo("第%d个答案 %d 映射到点位 %d，精停模式",
                              i + 1, llm_result, target_point)
                # 精停到任务点
                navi.park_at_point(goals[target_point][0],
                                   goals[target_point][1],
                                   goals[target_point][2],
                                   enable_precise=True)
                rospy.loginfo("已到达任务点：%d", target_point)
                navi.tts_client("到达任务点{}号".format(target_point))
                rospy.sleep(2)
            else:
                rospy.logwarn("LLM答案 %d 不在映射表中，跳过", llm_result)
        except ValueError:
            rospy.logwarn("LLM结果转换失败，跳过")

    # ---- 阶段三：前往终点（index 13） ----
    rospy.loginfo("所有任务点已完成，前往终点...")
    navi.tts_client("前往终点")
    # 第一次尝试
    if not navi.park_at_point(goals[13][0], goals[13][1], goals[13][2],
                              enable_precise=True):
        rospy.logwarn("终点导航失败，尝试重试")
        # 失败重试一次
        navi.park_at_point(goals[13][0], goals[13][1], goals[13][2],
                           enable_precise=True)

    # ---- 比赛结束 ----
    rospy.loginfo("已到达终点")
    navi.tts_client("到达终点，比赛结束")
    navi.play_audio(music_end_path)  # 播放结束音乐

    # 保持节点存活
    while not rospy.is_shutdown():
        r.sleep()
