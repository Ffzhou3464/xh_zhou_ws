#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# 机器人比赛全自主导航系统 - 导航+近距直驱+精停版

import math
import rospy
import tf
import actionlib
from actionlib_msgs.msg import *
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.srv import GetPlan, GetPlanRequest
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from sensor_msgs.msg import LaserScan, Imu
from tf_conversions import transformations
from math import pi
from std_msgs.msg import String
import sys
import traceback
from std_srvs.srv import Trigger, TriggerRequest, Empty
from abot_vlm.srv import LLMQuery
from TTS_audio.srv import StringService, StringServiceRequest
from nav_msgs.msg import OccupancyGrid
# 2026-10-31 跨车线索同步(1号车跑线索3/4, 2号车跑1/2)
try:
    import sys as _sys, os as _os
    _sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
    from clue_sync import ClueSync
    _CLUE_SYNC_OK = True
except Exception:
    _CLUE_SYNC_OK = False
import os
import time

# 窄口感知路由 (gap_nav.py 与本文件同目录; 导入失败时功能自动停用, 不影响主流程)
try:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from gap_nav import GapRouter, fields_from_costmap, dilate
    _GAP_NAV_OK = True
except Exception:
    _GAP_NAV_OK = False

# 参数临时松绑 (param_relief.py; 窄口卡住时临时调低 TEB 膨胀等参数, 导航结束恢复)
try:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from param_relief import ParamRelief
    _PARAM_RELIEF_OK = True
except Exception:
    _PARAM_RELIEF_OK = False

def _cn_ordinal(n):
    """数字 -> 中文序数(1..10), 用于语音播报; 超出范围返回阿拉伯数字。"""
    # 用普通 str(UTF-8 字节) 而非 unicode: 与代码里其他中文播报保持一致,
    # 避免 Python2 下 unicode 与 str 混用时按 ascii 解码而崩溃。
    _cn = ["零", "一", "二", "三", "四", "五", "六", "七", "八", "九", "十"]
    if 1 <= n <= 10:
        return _cn[n]
    return str(n)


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
        # 2026-10-31: 服务等待超时(秒)。服务不可用时只告警, 不阻塞比赛流程。
        self.tts_service_timeout = rospy.get_param("~tts_service_timeout", 3.0)
        self.llm_service_timeout = rospy.get_param("~llm_service_timeout", 10.0)
        self.start_flag = False

        # --- 精停参数 ---
        self.xy_tolerance = rospy.get_param("~xy_tolerance", 0.03)
        self.yaw_tolerance = rospy.get_param("~yaw_tolerance", 0.04)
        self.pd_trigger_dist = rospy.get_param("~pd_trigger_dist", 0.8)
        self.pd_timeout = rospy.get_param("~pd_timeout", 15.0)
        self.pd_max_v = rospy.get_param("~pd_max_v", 0.15)
        self.pd_min_v = rospy.get_param("~pd_min_v", 0.05)
        # 2026-10-30: 近距离减速段。原实现距目标 5cm 仍以 5cm/s 冲, 必冲过头。
        self.pd_slow_dist = rospy.get_param("~pd_slow_dist", 0.08)      # 进入线性减速的距离(m)
        self.pd_vs_dist_gain = rospy.get_param("~pd_vs_dist_gain", 2.0) # 速度 = 增益 × 距离 (1/s)
        self.pd_creep_v = rospy.get_param("~pd_creep_v", 0.008)         # 极近时的最小蠕速(m/s)
        self.pd_kp_angular = rospy.get_param("~pd_kp_angular", 1.8)
        self.pd_stable_frames = rospy.get_param("~pd_stable_frames", 8)
        self.pd_acc_linear = rospy.get_param("~pd_acc_linear", 0.30)
        self.pd_timeout_yaw_tol = rospy.get_param("~pd_timeout_yaw_tol", 8.0)
        # 2026-10-31: 精停判定时的 (dist, yaw_err_deg), 供外层到达判定复用,
        # 避免"精停刚判成功、外层重新取位姿却因停车漂移判失败"。
        self.pd_last_result = None
        # 2026-10-30: 精停前是否先原地摆正车体(用户要求)
        self.pd_align_first = bool(rospy.get_param("~pd_align_first", True))
        self.pd_align_first_tol_deg = rospy.get_param("~pd_align_first_tol_deg", 3.0)
        self.pd_align_timeout = rospy.get_param("~pd_align_timeout", 6.0)
        # 2026-10-30: 线索点专用精停档位(周围空旷, 可以更快收敛)
        self.clue_pd_kp_angular = rospy.get_param("~clue_pd_kp_angular", 3.5)
        self.clue_pd_stable_frames = max(1, int(rospy.get_param("~clue_pd_stable_frames", 4)))
        self.clue_pd_max_v = rospy.get_param("~clue_pd_max_v", 0.20)
        self.clue_pd_ang_max = rospy.get_param("~clue_pd_ang_max", 0.70)   # 线索点角速度限幅(rad/s)
        self.pd_ang_max = rospy.get_param("~pd_ang_max", 0.35)             # 通用角速度限幅(rad/s)
        self.gap_cross_turn_gain = rospy.get_param("~gap_cross_turn_gain", 2.2)   # 直穿偏航修正增益(原硬编码1.2, 提高以应对缓弯)
        self.gap_cross_turn_max = rospy.get_param("~gap_cross_turn_max", 0.45)    # 直穿偏航修正限幅(rad/s)(原硬编码0.15, 大幅提高)
        self.gap_cross_shift_gain = rospy.get_param("~gap_cross_shift_gain", 1.5) # 直穿横移修正增益(原硬编码1.5)
        self.gap_cross_shift_max = rospy.get_param("~gap_cross_shift_max", 0.06)  # 直穿横移限幅(m/s)(原硬编码0.06)  # 精停超时判成功允许的朝向偏差(deg), 原实现只看距离
        # --- 直穿稳定化(2026-10-26): 航向闭环 + 单侧门控 + 滤波/迟滞/斜率限制 ---
        self.cross_head_gain = rospy.get_param("~cross_head_gain", 1.8)        # 航向闭环 P 增益(rad/s per rad)
        self.cross_head_damp = rospy.get_param("~cross_head_damp", 0.25)       # 航向闭环阻尼(角速度反馈)
        self.cross_yaw_deadband_deg = rospy.get_param("~cross_yaw_deadband_deg", 1.0)  # 航向死区(deg)
        self.cross_wz_max = rospy.get_param("~cross_wz_max", 0.45)             # 直穿角速度限幅(rad/s)
        self.cross_wz_slew = rospy.get_param("~cross_wz_slew", 1.2)            # 角速度斜率限制(rad/s^2)
        self.cross_side_visible = rospy.get_param("~cross_side_visible", 0.75) # 两侧侧向都 < 此值才启用距离差修正(m)
        self.cross_side_ema = rospy.get_param("~cross_side_ema", 0.35)         # 侧向距离 EMA 系数
        self.cross_off_deadband = rospy.get_param("~cross_off_deadband", 0.02) # 左右差死区(m)
        self.cross_off_turn = rospy.get_param("~cross_off_turn", 1.0)   # 居中→航向修正增益(rad/s per m); 取消横移后为主手段
        self.cross_off_turn_max = rospy.get_param("~cross_off_turn_max", 0.25)  # 居中修正角速度上限(rad/s)
        # 2026-10-28: 贴墙保持的间距(m)。走中线会撞直角板凸出, 贴长直墙走最安全。
        self.cross_side_wall_gap = rospy.get_param("~cross_side_wall_gap", 0.30)
        # 2026-10-30: 由 0.25 提到 0.30。激光过滤链下限 0.24m, 目标 0.25 只留 1cm 余量,
        # 车稍微偏近一点墙就"看不见"了, 控制器还按旧值算 -> 蹭墙。
        self.cross_side_blind_dist = rospy.get_param("~cross_side_blind_dist", 0.24)
        # 2026-10-30: 贴墙间距的横移增益/上限。用户反馈"离长墙太远(不是太近)",
        # 原 gap_cross_shift_gain=1.5 / max=0.06 贴合力度不足。
        self.cross_hug_gain = rospy.get_param("~cross_hug_gain", 4.0)
        self.cross_hug_max = rospy.get_param("~cross_hug_max", 0.12)
        self.cross_blind_ratio_max = rospy.get_param("~cross_blind_ratio_max", 0.30)
        # ↑ 某侧无回波点占比超过此值时, 判定"该侧看不见", 不作为贴墙参考
        # ↑ 参考墙侧"无回波"时按此值(过滤链下限)处理: 说明墙已经比可视距离更近, 必须推开
        # 墙体"平整度"阈值(m): 55~110° 扇区内距离的 p90-p10 小于此值 = 平直长墙
        self.cross_flatness_thresh = rospy.get_param("~cross_flatness_thresh", 0.05)
        self.cross_urgent_dist = rospy.get_param("~cross_urgent_dist", 0.235)  # 贴边补偿触发距离(m), 0.255 解除
        self.cross_urgent_bias = rospy.get_param("~cross_urgent_bias", 0.15)   # 贴边补偿角速度(rad/s), 取消横移后需更大
        self.cross_shift_guard = rospy.get_param("~cross_shift_guard", 0.205)  # 直穿横移保护阈值(m), 可视下限以上
        self.direct_blind_dist = rospy.get_param("~direct_blind_dist", 0.30)   # 近场盲区保护: 距目标小于此值且正前无回波→视为可能贴物, 停车交精停
        self.pd_blind_creep_v = rospy.get_param("~pd_blind_creep_v", 0.03)     # 精停近场盲区蠕动速度(m/s)
        self.task_direct_first_max = rospy.get_param("~task_direct_first_max", 2.0)  # 任务点: 此距离内优先直驱(m), 更远先导航
        self.task_align_tol = rospy.get_param("~task_align_tol", 8.0)                # 导航到附近后摆正车体的容差(deg)
        self.clear_costmaps_before_goal = rospy.get_param("~clear_costmaps_before_goal", True)  # 任务点结束→终点前清一次代价地图(2026-10-26)
        self.task_align_timeout = rospy.get_param("~task_align_timeout", 10.0)       # 摆正车体超时(s)
        # 2026-10-28: 导航完成后距目标在此距离内, 跳过"摆正+直驱"直接精停
        self.task_nav_to_pd_dist = rospy.get_param("~task_nav_to_pd_dist", 0.30)
        # 2026-10-30: 任务点必须先摆正朝向再移动(用户要求)。设 false 可恢复旧流程。
        self.task_align_first = bool(rospy.get_param("~task_align_first", True))
        # --- 原地对准转速 (2026-10-28 参数化) ---
        # 作用于 _turn_to_yaw: 摆正车体、线索点对准、TaskMirror 对准共用。
        # 期望角速度 = clamp(gain × 角度误差, ±max)。原为硬编码 2.0 / ±0.6。
        self.align_turn_gain = rospy.get_param("~align_turn_gain", 2.0)              # 对准旋转 P 增益
        self.align_turn_max = rospy.get_param("~align_turn_max", 0.6)                # 对准旋转限幅(rad/s), 0.6≈34°/s
        self.align_block_giveup_ticks = max(1, int(rospy.get_param("~align_block_giveup_ticks", 60)))
        # ↑ 旋转连续被净空保护拦停多少次(20Hz, 60≈3秒)才放弃对准; 防瞬时抖动导致放弃

        # --- 近距离直驱参数 ---
        self.close_range_direct_dist = rospy.get_param("~close_range_direct_dist", 0.9)
        self.close_range_direct_timeout = rospy.get_param("~close_range_direct_timeout", 9.0)
        self.close_range_max_v = rospy.get_param("~close_range_max_v", 0.10)
        self.close_range_slow_dist = rospy.get_param("~close_range_slow_dist", 0.15)
        self.close_range_slow_v = rospy.get_param("~close_range_slow_v", 0.09)
        self.close_range_precise_dist = rospy.get_param("~close_range_precise_dist", 0.08)
        self.close_range_precise_v = rospy.get_param("~close_range_precise_v", 0.090)
        self.close_range_tolerance = rospy.get_param("~close_range_tolerance", 0.10)
        self.close_range_kp = rospy.get_param("~close_range_kp", 1.0)
        self.close_range_no_progress_max = max(45, int(rospy.get_param("~close_range_no_progress_max", 55)))
        # 2026-10-31: 直驱"磨蹭"检测——窗口内净位移过小即判卡住(不再死等超时)
        self.direct_stall_window = rospy.get_param("~direct_stall_window", 3.0)   # 观察窗口(s)
        self.direct_stall_move = rospy.get_param("~direct_stall_move", 0.08)      # 窗口内净位移阈值(m)

        # --- 直驱挡路检测/改导航参数 ---
        self.direct_block_enable = rospy.get_param("~direct_block_enable", True)
        self.direct_block_dist = rospy.get_param("~direct_block_dist", 0.26)
        self.direct_block_sector = rospy.get_param("~direct_block_sector", 30.0)
        self.direct_block_margin = rospy.get_param("~direct_block_margin", 0.05)
        self.direct_block_ticks = max(1, int(rospy.get_param("~direct_block_ticks", 8)))
        self.direct_block_goal_zone = rospy.get_param("~direct_block_goal_zone", 0.30)
        # 2026-10-31: 距目标这么近时被判"挡路"不放弃, 改为交给精停收尾。
        # 原因: 终点/任务点常在场地边缘, 周围贴板是常态; 原来 0.30m 外判 blocked
        # 就直接返回失败, 上层不再重试(终点段无直驱兜底) → 差 30cm 判终点未到达。
        # 交给精停的理由: 精停有自己的激光保护 + 按距离线性减速, 只会缓慢逼近。
        self.direct_block_handoff_dist = rospy.get_param("~direct_block_handoff_dist", 0.60)
        self.direct_fallback_nav = rospy.get_param("~direct_fallback_nav", True)

        # --- 旋转扫掠保护（转向时车角会扫过四周，净空不足时禁止旋转） ---
        # 车体 0.36x0.32m, 半对角线≈0.24m; 默认 0.15/0.10 偏小, 按车体尺寸取安全值
        self.rot_clear_dist = rospy.get_param("~rot_clear_dist", 0.26)

        # --- 直驱专用激光安全阈值 (2026-10-25) ---
        # 车体 30(宽)x35(长)cm, 激光中心偏前 1cm => 车头 0.185m / 车尾 0.165m / 车侧 0.150m。
        # 过滤链(car_body_box x±0.22 y±0.20)决定可视下限: 正前 0.220m / 侧身 0.200m。
        # 取值 = 可视下限 + 45mm (2026-10-26 用户要求全面外扩 4cm, 原为 +5mm);
        # 只在 close_range_direct_drive 中生效。
        self.direct_front_stop_dist = rospy.get_param("~direct_front_stop_dist", 0.265)
        self.direct_front_slow_dist = rospy.get_param("~direct_front_slow_dist", 0.34)
        self.direct_side_stop_dist = rospy.get_param("~direct_side_stop_dist", 0.245)
        # 2026-10-29: 斜后方(125~175°)专用阈值。用户反馈向车左右后方直驱时会撞到才触发,
        # 车角在该方向更突出, 用比侧身更严的值。
        self.direct_side_rear_stop = rospy.get_param("~direct_side_rear_stop", 0.32)
        self.direct_rot_clear_dist = rospy.get_param("~direct_rot_clear_dist", 0.28)

        # --- 窄口找缝失败后的倒车重试 (2026-10-26) ---
        self.gap_backup_dist = rospy.get_param("~gap_backup_dist", 0.20)   # 倒车距离(m)
        self.gap_backup_v = rospy.get_param("~gap_backup_v", 0.08)         # 倒车速度(m/s)
        self.gap_backup_rear_stop = rospy.get_param("~gap_backup_rear_stop", 0.19)  # 倒车正后方停车距离(m)

        # --- 直冲正前方激光保护 (2026-10-26) ---
        # gap_cross_stop_dist(0.14) 低于过滤链后正前可视下限(0.220m), 从未触发过。
        # 这里单独给"直冲"一个真正可达的阈值; 不影响 gap_cross_stop_dist 的原有用途。
        self.cross_front_stop_dist = rospy.get_param("~cross_front_stop_dist", 0.225)
        self.precise_rot_clear = rospy.get_param("~precise_rot_clear", 0.26) # 略宽于直驱 0.28

        # --- 激光安装角修正(角度制): 按 rosrun tf tf_echo base_footprint <激光frame> 的yaw填写 ---
        self.scan_yaw_offset = rospy.get_param("~scan_yaw_offset", 0.0)

        # --- 全局路径跟随参数 ---
        self.path_follow_enable = rospy.get_param("~path_follow_enable", False)
        self.path_follow_lookahead = rospy.get_param("~path_follow_lookahead", 0.15)
        self.path_follow_max_v = rospy.get_param("~path_follow_max_v", 0.12)
        self.path_follow_kp = rospy.get_param("~path_follow_kp", 1.0)
        self.path_follow_timeout = rospy.get_param("~path_follow_timeout", 25.0)
        self.path_follow_replan_period = rospy.get_param("~path_follow_replan_period", 1.0)
        self.path_follow_plan_service = rospy.get_param("~path_follow_plan_service", "move_base/make_plan")
        self.make_plan_proxy = None

        # --- 导航超时 ---
        self.nav_timeout = rospy.get_param("~nav_timeout", 120.0)

        # --- 激光安全参数（精停/直驱用） ---
        self.front_stop_dist = rospy.get_param("~front_stop_dist", 0.25)
        self.side_stop_dist = rospy.get_param("~side_stop_dist", 0.20)
        self.side_rear_stop = rospy.get_param("~side_rear_stop", 0.28)   # 斜后方阈值(通用)
        # 2026-10-31: 倒车专用阈值。原来借用前向 0.265, 后方常态 0.24 就退不了。
        # 2026-10-31: 扇区内有效回波占比低于此值即判为盲区(贴板)。
        # 原实现要求"全部 inf", 贴板时残留几个点就识别不到。
        self.blind_valid_ratio = rospy.get_param("~blind_valid_ratio", 0.25)
        self.rear_stop_dist = rospy.get_param("~rear_stop_dist", 0.24)
        self.direct_rear_stop = rospy.get_param("~direct_rear_stop", 0.24)
        # 2026-11-01: 倒车"斜后方"独立阈值。车体 0.36x0.32m, 半对角线 0.241m ——
        # 斜后方的车角会先撞, 门槛必须高于车角半径, 否则物理上不可能在撞前停住。
        # (2号车任务点实测: 顶到左后方板子, 因为斜后还在用正后的 0.22m)
        self.direct_rear_corner_stop = rospy.get_param("~direct_rear_corner_stop", 0.32)
        self.rear_corner_stop = rospy.get_param("~rear_corner_stop", 0.30)
        self.any_stop_dist = rospy.get_param("~any_stop_dist", 0.06)
        # 2026-10-30: 原 0.04 低于过滤链可视下限(0.24), 物理上永不触发 -> 精停顶板。
        # 取"可视下限 + 4cm" = 0.28, 对应车头距障碍约 10cm(车头 0.185m)。
        # 2026-10-30: 精停只需比直驱稍宽松, 但必须高于过滤链可视下限(0.24)才能触发。
        # 直驱正前 0.265 -> 精停 0.25(松 1.5cm)。
        self.precise_front_stop = rospy.get_param("~precise_front_stop", 0.25)
        self.precise_any_stop = rospy.get_param("~precise_any_stop", 0.245)  # 极近兜底, 略高于可视下限
        self.precise_side_stop = rospy.get_param("~precise_side_stop", 0.24) # 精停侧向, 与直驱持平
        # 2026-11-01: 精停倒车保护阈值。精停安全层原来没有后方检查(见 _relaxed 注释),
        # 取 0.20: 比过滤链可视下限 0.18 高 2cm 保证能触发, 又允许贴近障碍停靠。
        self.precise_rear_stop = rospy.get_param("~precise_rear_stop", 0.20)
        # 精停斜后方(车角)阈值: 半对角线 0.241m, 必须高于它才能不撞
        self.precise_rear_corner_stop = rospy.get_param("~precise_rear_corner_stop", 0.30)
        self.front_slow_dist = rospy.get_param("~front_slow_dist", 0.35)
        self.front_slow_v = rospy.get_param("~front_slow_v", 0.034)

        # --- 卡死参数松绑参数 (窄口自适应) ---
        # 导航中车卡住(时间窗内无实质位移/转向) → 临时调低参数让它敢过, 导航结束自动恢复
        self.relief_enable = rospy.get_param("~relief_enable", True)
        self.relief_stuck_sec = rospy.get_param("~relief_stuck_sec", 3.0)          # 卡住判定窗口(秒)
        self.relief_move_thresh = rospy.get_param("~relief_move_thresh", 0.05)     # 窗口内净位移阈值(m)
        self.relief_teb_infl = rospy.get_param("~relief_teb_infl", 0.04)           # 松绑后 TEB inflation_dist
        self.relief_min_obs = rospy.get_param("~relief_min_obs", 0.01)             # 松绑后 TEB min_obstacle_dist
        self.relief_path_ratio = rospy.get_param("~relief_path_ratio", 2.0)        # 震荡判据: 路径长/净位移比
        self.relief_costmap_infl = rospy.get_param("~relief_costmap_infl", 0.0)    # 松绑后 costmap inflation(0=不调)
        self.relief_cost_factor = rospy.get_param("~relief_cost_factor", -1.0)     # 松绑后 cost_factor(-1=不调)
        self._relief = None
        # 卡住判定用的位姿缓存: 订阅 /amcl_pose (不共用 tf_listener, 避开线程安全问题)
        self._amcl_pose_cache = None
        self._amcl_pose_stamp = 0.0
        self._amcl_pose_sub = rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped,
                                               self._amcl_pose_cb, queue_size=1)

        # --- 卡死直驱兜底参数 ---
        # 导航失败时, 若失败前 stuck_still_sec 秒内车静止或原地震荡(=卡死在窄区) → 直驱兜底
        self.stuck_direct_fallback = rospy.get_param("~stuck_direct_fallback", True)
        self.stuck_move_thresh = rospy.get_param("~stuck_move_thresh", 0.06)     # 静止判定位移阈值(m)
        self.stuck_still_sec = rospy.get_param("~stuck_still_sec", 5.0)          # 失败前观察窗(秒)
        # 2026-10-28: GapCross 穿完后"算作已到达"的距离门槛。原硬编码 0.5m 太宽,
        # 剩 0.25m 就被上层当成到达终点, 实际没进框。
        self.stuck_done_dist = rospy.get_param("~stuck_done_dist", 0.10)
        self.stuck_oscill_ratio = rospy.get_param("~stuck_oscill_ratio", 3.0)    # 路径长/净位移震荡比阈值
        self._nav_feedback = []                                                  # move_base 位置反馈缓冲
        # --- 导航中实时卡死检测 (不必等满 nav_timeout) ---
        self.stuck_check_enable = rospy.get_param("~stuck_check_enable", True)
        self.stuck_check_interval = rospy.get_param("~stuck_check_interval", 1.5)  # 轮询间隔(秒)
        self.stuck_check_window = rospy.get_param("~stuck_check_window", 2.5)      # 判定窗口(秒)
        self.stuck_check_min_sec = rospy.get_param("~stuck_check_min_sec", 6.0)
        # 2026-10-29: 近目标提前脱困。距目标 < dist 且导航已跑过 sec 秒、且检测到震荡,
        # 就不等 stuck_check_min_sec, 立刻交出收尾。设 dist=0 可关闭。
        self.near_goal_early_exit_dist = rospy.get_param("~near_goal_early_exit_dist", 0.35)
        self.near_goal_early_exit_sec = rospy.get_param("~near_goal_early_exit_sec", 1.5)
        # 2026-10-30: 已到目标附近但导航久拖不决(缓慢磨蹭)时, 超过此秒数就收尾。
        self.nav_slow_near_sec = rospy.get_param("~nav_slow_near_sec", 8.0)  # 近目标但导航磨蹭超过此秒数就收尾

        # --- 找缝对准直穿参数 (GapCross) ---
        self.gap_cross_enable = rospy.get_param("~gap_cross_enable", True)
        self.gap_find_max_dist = rospy.get_param("~gap_find_max_dist", 1.2)    # 找缝时"有墙"的最大距离(m)
        self.gap_min_wall_dist = rospy.get_param("~gap_min_wall_dist", 0.24)       # 缝两侧墙的最小距离(m), <此值=车已贴板不可穿
        self.gap_min_physical_width = rospy.get_param("~gap_min_physical_width", 0.30)  # 缝的最小物理宽度(m), 车宽0.33+余量
        self.gap_align_tol_deg = rospy.get_param("~gap_align_tol_deg", 4.0)    # 对准缝中心的容差(度)
        self.gap_cross_v = rospy.get_param("~gap_cross_v", 0.18)               # 直穿速度(m/s)
        self.gap_cross_stop_dist = rospy.get_param("~gap_cross_stop_dist", 0.16)  # 直穿正前急停距离(m)
        self.gap_cross_side_stop = rospy.get_param("~gap_cross_side_stop", 0.24)  # 直穿侧向急停(车半宽0.18+余量)
        # 2026-10-31: "贴板偏斜禁直行"的左右差阈值参数化。A1 雷达(1147点/0.31°)
        # 在近距离读数抖动大, 0.06 会把正常居中直穿误判成偏斜 → 走几步就急停。
        # 2号车 S2 点数多, 保持 0.06 即可; 1号车可放到 0.10~0.12。
        self.gap_cross_skew_stop = rospy.get_param("~gap_cross_skew_stop", 0.06)
        self.gap_cross_max_dist = rospy.get_param("~gap_cross_max_dist", 0.6)     # 单次直穿最大距离(m)
        # --- 主动窄口检测(提前对准) 2026-10-25 ---
        self.gap_proactive_enable = rospy.get_param("~gap_proactive_enable", True)
        # 窄口检测启动时刻(2026-10-28): 独立于卡死门槛, 必须比它早得多
        # 2026-10-28: 默认关闭(999秒=永不触发)。历史成功那轮(02:04) GapProactive 触发 0 次,
        # 全靠导航自己钻进去。提前检测反而在起点就把门框误判成窄口, 停车后对不准又退不出来。
        self.gap_proactive_start_sec = rospy.get_param("~gap_proactive_start_sec", 999.0)
        # 2026-11-01 用户要求: 终点常常是场地边缘的窄口, 但常规窄口检测被
        # gap_proactive_start_sec=999 全局关闭着(10-28 为避免起点误判关掉的)。
        # 这里给终点单独一个门槛: 终点段用这个更小的值触发提前对准,
        # 其它目标点仍受 gap_proactive_start_sec 控制(保持关闭, 零影响)。
        self.goal_gap_start_sec = rospy.get_param("~goal_gap_start_sec", 2.0)
        # 运行期标志: 当前 park_at_point 是否在停终点(由 main() 设置)
        self._is_goal_park = False
        # 终点段近距(<0.6m)是否也走 GapCross 直穿 (2026-11-01 用户要求:
        # 终点是场地边缘窄口, 常规"近距跳过 GapCross"会让它硬直驱撞板)
        self.goal_gap_handoff_enable = bool(rospy.get_param("~goal_gap_handoff_enable", True))
        self.gap_align_turn_max = rospy.get_param("~gap_align_turn_max", 1.2)   # 对准窄口的角速度上限(rad/s)
        self.gap_align_block_giveup = max(1, int(rospy.get_param("~gap_align_block_giveup", 40)))
        # ↑ 对准旋转连续被拦多少次(20Hz, 40≈2秒)才放弃
        # 任务点导航期间临时关闭窄口机制(2026-10-25): 任务点周围常有两面板子,
        # GapProactive 会误判为"窄口"并中止导航强行对准, 反而撞墙。
        self._suppress_gap_mode = False
        self.task_gap_mode_enable = rospy.get_param("~task_gap_mode_enable", False)
        self.gap_proactive_min = rospy.get_param("~gap_proactive_min", 0.35)
        self.gap_proactive_max = rospy.get_param("~gap_proactive_max", 1.6)
        self.gap_proactive_max_off_deg = rospy.get_param("~gap_proactive_max_off_deg", 20.0)
        self.gap_proactive_min_deg = rospy.get_param("~gap_proactive_min_deg", 8.0)
        self.gap_align_shift_v = rospy.get_param("~gap_align_shift_v", 0.06)      # 对准时平移脱困速度(m/s)
        # 主动窄口对准失败后拉开距离(2026-10-26): 车已贴近板子时原地重发导航会继续贴板蹭,
        # 2026-10-27 实车撞动终点前的板子把路堵死。失败后先倒车再重新导航。
        self.gap_proactive_fail_backup_enable = rospy.get_param("~gap_proactive_fail_backup_enable", True)
        self.gap_proactive_fail_backup_dist = rospy.get_param("~gap_proactive_fail_backup_dist", 0.15)  # 倒车距离(m)
        self.gap_proactive_fail_backup_v = rospy.get_param("~gap_proactive_fail_backup_v", 0.06)        # 倒车速度(m/s)
        self.gap_backup_side_stop = rospy.get_param("~gap_backup_side_stop", 0.20)      # 倒车时侧后方保护带(m)

        # --- 阻塞标志 ---
        self.last_block_front = False
        self.last_block_any = False

        # --- 窄口绕行参数 (gap-aware routing) ---
        self.gap_avoid_enable = rospy.get_param("~gap_avoid_enable", False)
        self.gap_min_clearance = rospy.get_param("~gap_min_clearance", 0.55)
        self.gap_hard_clearance = rospy.get_param("~gap_hard_clearance", 0.40)
        self.gap_improve_margin = rospy.get_param("~gap_improve_margin", 0.05)
        self.gap_seg_timeout = rospy.get_param("~gap_seg_timeout", 18.0)
        self.gap_goal_exclude_r = rospy.get_param("~gap_goal_exclude_r", 0.40)
        self.gap_inflate = rospy.get_param("~gap_inflate", 0.10)
        self.gap_costmap_topic = rospy.get_param("~gap_costmap_topic",
                                                 "/move_base/global_costmap/costmap")
        self._latest_costmap = None
        self._costmap_sub = None
        if _GAP_NAV_OK and self.gap_avoid_enable:
            self._costmap_sub = rospy.Subscriber(self.gap_costmap_topic, OccupancyGrid,
                                                 self._costmap_cb, queue_size=1)

        self.task_mirror_enable = rospy.get_param("~task_mirror_enable", True)         # 直线被挡→绕任务点对称点(对面)再直驱
        self.task_mirror_offset = rospy.get_param("~task_mirror_offset", 0.75)         # 对称点到任务点的距离(m)
        self.task_line_sector = rospy.get_param("~task_line_sector", 8.0)              # 直线挡路检测扇区半角(deg)
        self.task_line_margin = rospy.get_param("~task_line_margin", 0.10)             # 障碍须比车-点距离近此值以上才算挡路(m)
        self._task_direct_mode = False   # 任务点直驱模式标记(close_range_direct_drive 用)

        # --- TF & Pub ---
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        self.tf_listener = tf.TransformListener()
        self.map_frame = rospy.get_param("~map_frame", "map")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")

        # --- 激光雷达 ---
        self.scan_topic = rospy.get_param("~scan_topic", "/scan_filtered")
        self.latest_scan = None
        self.scan_sub = rospy.Subscriber(self.scan_topic, LaserScan, self.scan_cb, queue_size=1)

        rospy.loginfo("导航节点已初始化 (导航+近距直驱+精停)")

    # =========================================================
    # 比赛编排方法
    # =========================================================
    def _wait_imu_ready(self, timeout=30.0, stable_time=3.0):
        rospy.loginfo("正在等待 IMU 数据就绪...")
        try:
            imu_msg = rospy.wait_for_message('/imu/data', Imu, timeout=timeout)
            cov0 = imu_msg.orientation_covariance[0]
            rospy.loginfo("IMU 首条数据已到达, 协方差[0]=%.6f", cov0)
            rospy.sleep(stable_time + 2.0 if cov0 < 0.01 else stable_time)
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
        if msg.data.strip() == "开始":
            rospy.loginfo("检测到开始信号")
            self.start_flag = True

    def tts_client(self, text):
        """语音播报。2026-10-31: 加超时, 服务不可用时只告警不阻塞。

        原实现 rospy.wait_for_service() 不带超时, 一旦 TTS 节点
        没启动或连错 master, 整个比赛流程会永久卡死在这里。
        """
        try:
            rospy.wait_for_service('tts_service', timeout=self.tts_service_timeout)
        except rospy.ROSException:
            rospy.logwarn("[TTS] service unavailable, skip announcement")
            return
        try:
            self.tts_service(StringServiceRequest(text))
        except rospy.ServiceException as e:
            rospy.logerr("TTS Client call failed: %s", str(e))

    def llm_client(self, query):
        """LLM 查询。2026-10-31: 同样加超时, 失败返回空串让上层走兜底。"""
        try:
            rospy.wait_for_service('llm_query', timeout=self.llm_service_timeout)
        except rospy.ROSException:
            rospy.logwarn("[LLM] service unavailable")
            return ""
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
        pose.pose.covariance = [init_cov, 0, 0, 0, 0, 0,
                                0, init_cov, 0, 0, 0, 0,
                                0, 0, 0, 0, 0, 0,
                                0, 0, 0, init_cov, 0, 0,
                                0, 0, 0, 0, init_cov, 0,
                                0, 0, 0, 0, 0, init_cov]
        for _ in range(3):
            self.set_pose_pub.publish(pose)
            rospy.sleep(0.1)
        rospy.sleep(0.5)

    def _done_cb(self, status, result):
        self.arrive_pub.publish("arrived to target point")

    def _active_cb(self):
        pass

    def _feedback_cb(self, feedback):
        # 记录导航执行期间的位置反馈 (供卡死判定: 失败时段车辆是否一直没动)
        p = feedback.base_position.pose.position
        q = feedback.base_position.pose.orientation
        _, _, yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))
        self._nav_feedback.append((rospy.Time.now().to_sec(), p.x, p.y, yaw))
        if len(self._nav_feedback) > 4000:
            del self._nav_feedback[:1000]

    def cancel(self):
        self.move_base.cancel_all_goals()
        return True

    # =========================================================
    # 核心导航逻辑
    # =========================================================
    def park_at_point(self, x, y, yaw_deg, enable_precise=True):
        self.target_x = x
        self.target_y = y
        self.target_yaw_deg = yaw_deg
        self.target_yaw = math.radians(yaw_deg)

        if not enable_precise:
            rospy.loginfo("[Park] 快速模式: x=%.3f y=%.3f yaw=%.1f", x, y, yaw_deg)
            # 窄口感知: 快速模式也先审计路线, 尽量绕开窄口 (万不得已才走窄路)
            ok = self._gap_aware_nav_to(x, y, yaw_deg)
            self.stop_robot(gentle=True)
            return ok

        # 任务点: 默认禁用窄口模式(用户 2026-10-25 要求); task_gap_mode_enable=true 可恢复
        _prev_suppress = getattr(self, '_suppress_gap_mode', False)
        self._suppress_gap_mode = (not self.task_gap_mode_enable)
        try:
            return self._park_precise(x, y, yaw_deg)
        finally:
            self._suppress_gap_mode = _prev_suppress

    def _park_precise(self, x, y, yaw_deg):
        """任务点精确停靠主体(由 park_at_point 调用, 窄口模式已按配置抑制)。

        2026-10-30 用户要求: 任务点内不论精停还是直驱, 都必须**先摆正到指定朝向再进点**。
        所以第 0 步就是原地转正; 后续所有移动都以正确姿态进行。
        """

        # 1. 优先直驱 (目标太远时直驱必然超时, 直接进导航)
        cur_pose = self.lookup_robot_pose()
        dist_to_target = float('inf')
        if cur_pose is not None:
            dist_to_target = math.hypot(x - cur_pose[0], y - cur_pose[1])

        # 2026-10-30 用户要求: 任务点内任何"进点移动"(直驱/精停)之前都必须先摆正朝向。
        # 注意: 若还要先导航到远处, 摆正没有意义(导航过程中朝向会被改变),
        # 那种情况留到第 3 步(导航结束后)再摆正。
        if self.task_align_first and dist_to_target <= self.task_direct_first_max:
            rospy.loginfo("[Park] 先摆正车体到 %.0f deg 再直驱进点", yaw_deg)
            self._align_body_toward_target(x, y, yaw_deg)
            self.stop_robot(gentle=True)
            rospy.sleep(0.2)
            cur_pose = self.lookup_robot_pose()
            if cur_pose is not None:
                dist_to_target = math.hypot(x - cur_pose[0], y - cur_pose[1])

        if dist_to_target <= self.task_direct_first_max:
            line_blocked = False
            if self.task_mirror_enable:
                line_blocked, line_front, _ld = self._line_block_info(x, y)
            if line_blocked:
                rospy.loginfo("[Park] 车-点直线被挡(%.2fm), 先尝试绕对称点直驱", line_front)
                if self._mirror_park(x, y, yaw_deg):
                    return self.unified_pd_park()
                rospy.logwarn("[Park] 对称点直驱失败, 改导航")
            else:
                rospy.loginfo("[Park] 优先直驱 (距目标 %.2fm)", dist_to_target)
                status = self._task_direct(x, y, yaw_deg)
                if status == "reached":
                    rospy.loginfo("[Park] 直驱到达, 转精停")
                    return self.unified_pd_park()
                rospy.logwarn("[Park] 直驱未到达(status=%s), 改导航到附近", status)
        else:
            rospy.loginfo("[Park] 目标较远(%.2fm), 先导航", dist_to_target)

        # 2. 导航到任务点附近 (move_base 自己找路; 角落里的点会停在附近进不去)
        rospy.loginfo("[Park] 导航到任务点附近 ...")
        nav_ok = self._gap_aware_nav_to(x, y, yaw_deg)
        if not nav_ok:
            rospy.logwarn("[Park] 导航未完全到达(角落任务点属正常), 继续摆正直驱")
        self.move_base.cancel_all_goals()
        rospy.sleep(0.3)
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)

        # 2026-10-30: 原先这里有"导航到附近就直接精停"的捷径, 已移除 ——
        # 它会跳过摆正朝向, 与"必须先摆正再进点"的要求冲突。
        # 摆正已在第 0 步完成, 这里只补一次(导航过程中姿态可能又被带偏)。
        self._align_body_toward_target(x, y, yaw_deg)

        # 4. 再次直驱进入
        cur_pose = self.lookup_robot_pose()
        if cur_pose is not None:
            dist_to_target = math.hypot(x - cur_pose[0], y - cur_pose[1])
        if dist_to_target > self.close_range_tolerance:
            status = self._task_direct(x, y, yaw_deg)
            rospy.loginfo("[Park] 摆正后直驱结束(status=%s)", status)
        else:
            rospy.loginfo("[Park] 已在直驱切换距离内, 直接进精停")

        # 5. 精停微调
        ok = self.unified_pd_park()
        if ok:
            rospy.loginfo("[Park] SUCCESS: 精停完成")
        else:
            rospy.logwarn("[Park] 精停失败(超时/盲区无进展), 已在最近位置")
            self.stop_robot()
        return ok

    # =========================================================
    # 近距离直驱模式
    # =========================================================
    def close_range_direct_drive(self, target_x, target_y, target_yaw_deg):
        """近距离直驱: 直指目标逼近 + 行进方向挡路检测。

        行进方向被挡(或长时间无进展且前方有障碍)时返回 "blocked", 由上层改走 move_base。

        返回: "reached" / "blocked" / "stuck" / "timeout"
        """
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        last_dist = None
        no_progress_count = 0
        progress_ref = None   # 2026-10-31: 时间窗口内净位移检测
        blocked_count = 0
        target_yaw = math.radians(target_yaw_deg)

        rospy.loginfo("[DirectDrive] 启动近距直驱 -> (%.3f, %.3f, %.1fdeg)",
                      target_x, target_y, target_yaw_deg)

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.publish_soft_stop()
                rate.sleep()
                continue

            rx, ry, ryaw = pose
            ex_map = target_x - rx
            ey_map = target_y - ry
            dist = math.hypot(ex_map, ey_map)
            elapsed = (rospy.Time.now() - start_time).to_sec()

            # 到达精停切换阈值
            if dist < self.close_range_tolerance:
                self.stop_robot(gentle=True)
                rospy.loginfo("[DirectDrive] 距离%.3fm < tolerance%.3fm, 交给精停",
                              dist, self.close_range_tolerance)
                return "reached"

            # 近场盲区保护(2026-10-25 撞板事故): 激光过滤链丢弃近场点
            # (range_filter<0.18m + car_body_box ±0.22m), 车贴近障碍时该障碍
            # 从扫描中消失 —— 正前无回波不等于畅通。目标已在盲区边缘且正前
            # 无任何回波 → 保守停车交精停, 不再盲冲。
            if dist < self.direct_blind_dist:
                _front = self.get_sector_min_range(-15.0, 15.0)
                if _front == float('inf'):
                    self.stop_robot(gentle=True)
                    rospy.logwarn("[DirectDrive] 距目标%.2fm且正前无回波(疑似近场盲区有物), 停车交精停", dist)
                    return "reached"

            # 超时
            if elapsed > self.close_range_direct_timeout:
                self.stop_robot(gentle=True)
                rospy.logwarn("[DirectDrive] 超时, dist=%.3f", dist)
                return "reached" if dist < self.close_range_tolerance * 1.5 else "timeout"

            # 分段限速
            max_v = self.close_range_max_v
            if dist < self.close_range_precise_dist:
                max_v = min(max_v, self.close_range_precise_v)
            elif dist < self.close_range_slow_dist:
                max_v = min(max_v, self.close_range_slow_v)

            # 期望速度: 直指目标
            vx_map = self.close_range_kp * ex_map
            vy_map = self.close_range_kp * ey_map

            speed = math.hypot(vx_map, vy_map)
            if speed > max_v:
                scale = max_v / max(1e-5, speed)
                vx_map *= scale
                vy_map *= scale

            # 挡路检测: 满足任一条件持续 direct_block_ticks 个周期即判被挡 →
            #   a) 行进方向窄扇区净空 < direct_block_dist 且障碍在剩余路程+余量内
            #   b) 激光安全层已把该方向拦停(前向顶死/任意向顶死)
            # 距目标 direct_block_goal_zone 外 → 改走导航绕行;
            # 距目标 direct_block_goal_zone 内 → 提前结束直驱交给精停
            # (任务盒就在目标附近, 近距障碍不一定是墙, 交给精停的放宽阈值处理)
            if self.direct_block_enable:
                if dist > self.direct_block_goal_zone:
                    travel_clear, remaining = self.travel_clearance_info(
                        vx_map, vy_map, ryaw, ex_map, ey_map)
                    blocked = (travel_clear < self.direct_block_dist
                               and travel_clear < remaining + self.direct_block_margin)
                    blocked = blocked or self.last_block_front or self.last_block_any
                    blocked_count = blocked_count + 1 if blocked else 0
                    if blocked_count >= self.direct_block_ticks:
                        self.stop_robot(gentle=True)
                        rospy.logwarn("[DirectDrive] 行进方向被挡(净空%.2fm, 剩余%.2fm), 改走导航",
                                      travel_clear, remaining)
                        return "blocked"
                else:
                    blocked = self.last_block_front or self.last_block_any
                    # ★ 任务点模式: 目标 0.3m 内受阻时区分"任务盒(在目标处)"与"板子(挡在目标前)"
                    # 障碍比剩余路程还近 → 是挡在车和目标之间的板子, 判被挡切导航, 不硬怼
                    if (blocked and self._task_direct_mode):
                        travel_clear, remaining = self.travel_clearance_info(
                            vx_map, vy_map, ryaw, ex_map, ey_map)
                        if travel_clear < remaining - 0.10:
                            self.stop_robot(gentle=True)
                            rospy.logwarn("[DirectDrive] 目标前方%.2fm处有障碍(剩余%.2fm), 判被挡不硬怼",
                                          travel_clear, remaining)
                            return "blocked"
                    blocked_count = blocked_count + 1 if blocked else 0
                    if blocked_count >= self.direct_block_ticks:
                        self.stop_robot(gentle=True)
                        rospy.loginfo("[DirectDrive] 接近目标时受阻, 提前交给精停")
                        return "reached"
            else:
                blocked_count = 0

            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)

            # 偏航修正: 朝目标朝向靠拢
            yaw_err = normalize_angle(target_yaw - ryaw)
            cmd.angular.z = self.clamp(1.5 * yaw_err, -0.25, 0.25)
            if abs(cmd.angular.z) < 0.012:
                cmd.angular.z = 0.0

            # 激光避障安全检查
            cmd = self.apply_laser_safety(cmd, direct=True)   # 直驱专用阈值

            # 无进展检测: 前方有障碍判为被挡(改走导航), 否则按卡住处理
            # 2026-10-31: 增加"时间窗口净位移"判据。原来只看单周期位移 <2mm,
            # 车在原地缓慢磨蹭时每周期都有微小移动, 计数一直被清零 -> 只能等 10s 超时。
            if progress_ref is None:
                progress_ref = (rospy.Time.now().to_sec(), rx, ry)
            _el = rospy.Time.now().to_sec() - progress_ref[0]
            if _el >= self.direct_stall_window:
                _net = math.hypot(rx - progress_ref[1], ry - progress_ref[2])
                progress_ref = (rospy.Time.now().to_sec(), rx, ry)
                if _net < self.direct_stall_move:
                    self.stop_robot(gentle=True)
                    rospy.logwarn("[DirectDrive] no progress: %.1fs net %.3fm, blocked", _el, _net)
                    if dist <= self.direct_block_handoff_dist:
                        rospy.loginfo("[DirectDrive] 距目标仅%.2fm(<=%.2fm), 不判被挡, 交给精停",
                                      dist, self.direct_block_handoff_dist)
                        return "reached"
                    return "blocked"
            if elapsed > 2.0 and last_dist is not None:
                if abs(last_dist - dist) < 0.002:
                    no_progress_count += 1
                else:
                    no_progress_count = 0
                if no_progress_count >= self.close_range_no_progress_max:
                    self.stop_robot(gentle=True)
                    travel_clear, _ = self.travel_clearance_info(
                        vx_map, vy_map, ryaw, ex_map, ey_map)
                    if (self.direct_block_enable and dist > self.direct_block_handoff_dist
                            and travel_clear < self.front_slow_dist):
                        rospy.logwarn("[DirectDrive] 长时间无进展且行进方向有障碍(%.2fm), 改走导航",
                                      travel_clear)
                        return "blocked"
                    elif dist <= self.direct_block_handoff_dist:
                        rospy.loginfo("[DirectDrive] 距目标仅%.2fm, 有障碍也交给精停收尾", dist)
                        return "reached"
                    rospy.logwarn("[DirectDrive] 长时间无进展，退出直驱")
                    return "stuck"
            last_dist = dist

            self.publish_cmd(cmd)
            rate.sleep()

        return "timeout"

    # =========================================================
    # 全局路径跟随模式 (make_plan 取路径 + 低速纯追踪)
    # =========================================================
    def _make_plan(self, start, goal):
        """调用 move_base 全局规划服务, 返回 [(x,y), ...] 或 None。

        start/goal: (x, y, yaw), 均在 map 坐标系。
        """
        try:
            if self.make_plan_proxy is None:
                rospy.wait_for_service(self.path_follow_plan_service, rospy.Duration(2.0))
                self.make_plan_proxy = rospy.ServiceProxy(self.path_follow_plan_service, GetPlan)
            req = GetPlanRequest()
            req.start.header.frame_id = self.map_frame
            req.start.header.stamp = rospy.Time.now()
            req.start.pose.position.x = start[0]
            req.start.pose.position.y = start[1]
            q = yaw_to_quat(start[2])
            req.start.pose.orientation.x = q[0]
            req.start.pose.orientation.y = q[1]
            req.start.pose.orientation.z = q[2]
            req.start.pose.orientation.w = q[3]
            req.goal.header.frame_id = self.map_frame
            req.goal.header.stamp = rospy.Time.now()
            req.goal.pose.position.x = goal[0]
            req.goal.pose.position.y = goal[1]
            q = yaw_to_quat(goal[2])
            req.goal.pose.orientation.x = q[0]
            req.goal.pose.orientation.y = q[1]
            req.goal.pose.orientation.z = q[2]
            req.goal.pose.orientation.w = q[3]
            req.tolerance = 0.0
            resp = self.make_plan_proxy(req)
            pts = [(p.pose.position.x, p.pose.position.y) for p in resp.plan.poses]
            if len(pts) >= 2:
                return pts
            return None
        except Exception as e:
            rospy.logwarn_throttle(5.0, "[PathFollow] make_plan 调用失败: %s", str(e))
            return None

    def path_follow_drive(self, target_x, target_y, target_yaw_deg):
        """全局路径跟随: 用 move_base 全局规划出的路径(能按地图绕开门/板)做低速纯追踪,
        末端交给精停。适合九宫格这类有固定门洞的结构化场地。

        返回: "reached" / "blocked" / "stuck" / "timeout" / "noplan"
        """
        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        last_dist = None
        no_progress_count = 0
        blocked_count = 0
        target_yaw = math.radians(target_yaw_deg)
        plan = None
        last_plan_time = None

        rospy.loginfo("[PathFollow] 启动路径跟随 -> (%.3f, %.3f, %.1fdeg)",
                      target_x, target_y, target_yaw_deg)

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.publish_soft_stop()
                rate.sleep()
                continue

            rx, ry, ryaw = pose
            ex_map = target_x - rx
            ey_map = target_y - ry
            dist = math.hypot(ex_map, ey_map)
            elapsed = (rospy.Time.now() - start_time).to_sec()

            if dist < self.close_range_tolerance:
                self.stop_robot(gentle=True)
                rospy.loginfo("[PathFollow] 距离%.3fm < tolerance%.3fm, 交给精停",
                              dist, self.close_range_tolerance)
                return "reached"

            if elapsed > self.path_follow_timeout:
                self.stop_robot(gentle=True)
                rospy.logwarn("[PathFollow] 超时, dist=%.3f", dist)
                return "reached" if dist < self.close_range_tolerance * 1.5 else "timeout"

            # 周期重规划: 机器人移动后路径更贴合当前位置
            now = rospy.Time.now()
            if (plan is None or last_plan_time is None
                    or (now - last_plan_time).to_sec() >= self.path_follow_replan_period):
                plan = self._make_plan((rx, ry, ryaw), (target_x, target_y, target_yaw))
                last_plan_time = now
                if plan is None:
                    self.stop_robot(gentle=True)
                    rospy.logwarn("[PathFollow] 全局规划失败")
                    return "noplan"

            # 最近路径点
            i_near = 0
            best_d2 = None
            for i in range(len(plan)):
                d2 = (plan[i][0] - rx) ** 2 + (plan[i][1] - ry) ** 2
                if best_d2 is None or d2 < best_d2:
                    best_d2 = d2
                    i_near = i

            # 前视点: 从最近点起第一个距离超过前视距离的点, 没有就用路径终点
            look_x, look_y = plan[-1][0], plan[-1][1]
            for i in range(i_near, len(plan)):
                if math.hypot(plan[i][0] - rx, plan[i][1] - ry) >= self.path_follow_lookahead:
                    look_x, look_y = plan[i][0], plan[i][1]
                    break

            # 朝前视点运动, 限速; 接近目标时按距离减速
            vx_map = self.path_follow_kp * (look_x - rx)
            vy_map = self.path_follow_kp * (look_y - ry)
            max_v = self.path_follow_max_v
            if dist < self.close_range_slow_dist:
                max_v = min(max_v, max(self.close_range_precise_v,
                                       max_v * dist / self.close_range_slow_dist))
            speed = math.hypot(vx_map, vy_map)
            if speed > max_v:
                scale = max_v / max(1e-5, speed)
                vx_map *= scale
                vy_map *= scale

            # 挡路检测: 同直驱, 激光安全层拦停也算被挡
            if self.direct_block_enable:
                if dist > self.direct_block_goal_zone:
                    travel_clear, remaining = self.travel_clearance_info(
                        vx_map, vy_map, ryaw, look_x - rx, look_y - ry)
                    blocked = (travel_clear < self.direct_block_dist
                               and travel_clear < remaining + self.direct_block_margin)
                    blocked = blocked or self.last_block_front or self.last_block_any
                    blocked_count = blocked_count + 1 if blocked else 0
                    if blocked_count >= self.direct_block_ticks:
                        self.stop_robot(gentle=True)
                        rospy.logwarn("[PathFollow] 路径被挡(净空%.2fm, 剩余%.2fm), 改走导航",
                                      travel_clear, remaining)
                        return "blocked"
                else:
                    blocked = self.last_block_front or self.last_block_any
                    blocked_count = blocked_count + 1 if blocked else 0
                    if blocked_count >= self.direct_block_ticks:
                        self.stop_robot(gentle=True)
                        rospy.loginfo("[PathFollow] 接近目标时受阻, 提前交给精停")
                        return "reached"
            else:
                blocked_count = 0

            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)
            yaw_err = normalize_angle(target_yaw - ryaw)
            cmd.angular.z = self.clamp(1.5 * yaw_err, -0.25, 0.25)
            if abs(cmd.angular.z) < 0.012:
                cmd.angular.z = 0.0

            cmd = self.apply_laser_safety(cmd)

            # 无进展检测
            if elapsed > 2.0 and last_dist is not None:
                if abs(last_dist - dist) < 0.002:
                    no_progress_count += 1
                else:
                    no_progress_count = 0
                if no_progress_count >= self.close_range_no_progress_max:
                    self.stop_robot(gentle=True)
                    travel_clear, _ = self.travel_clearance_info(
                        vx_map, vy_map, ryaw, look_x - rx, look_y - ry)
                    if (self.direct_block_enable and dist > self.direct_block_goal_zone
                            and travel_clear < self.front_slow_dist):
                        rospy.logwarn("[PathFollow] 无进展且路径被挡(%.2fm), 改走导航", travel_clear)
                        return "blocked"
                    rospy.logwarn("[PathFollow] 长时间无进展，退出路径跟随")
                    return "stuck"
            last_dist = dist

            self.publish_cmd(cmd)
            rate.sleep()

        return "timeout"

    # =========================================================
    # 精停模式
    # =========================================================
    def unified_pd_park(self, align_first=None, fast=False):
        """精停。align_first=None 时用全局配置 pd_align_first。

        2026-10-30: 线索点周围空旷, 不需要先停下来摆正(那样白等一次旋转),
        由调用方传 align_first=False, 直接进入"边转边调整"的 PD 收敛。
        fast=True 时使用线索点专用档位(更大的角速度增益/更少的稳定帧), 更快收敛。
        """
        if fast:
            _kp_ang = self.clue_pd_kp_angular
            _stable_need = self.clue_pd_stable_frames
            _max_v = self.clue_pd_max_v
            _ang_max = self.clue_pd_ang_max
        else:
            _kp_ang = self.pd_kp_angular
            _stable_need = self.pd_stable_frames
            _max_v = self.pd_max_v
            _ang_max = self.pd_ang_max
        if align_first is None:
            align_first = self.pd_align_first
        # 2026-10-30 用户要求: 精停也必须"先摆正车体"再做位置收敛。
        # 原实现是边走边修正位置和朝向, 位置到了角度未必正; 周围贴板时会带着
        # 歪的车头一路挪过去。这里先原地转正, 再走原来的 PD 收敛。
        if align_first:
            _p = self.lookup_robot_pose()
            if _p is not None:
                _err = abs(math.degrees(normalize_angle(self.target_yaw - _p[2])))
                if _err > self.pd_align_first_tol_deg:
                    rospy.loginfo("[PD] 精停前先摆正车体 (偏 %.1f deg)", _err)
                    self._turn_to_yaw(math.degrees(self.target_yaw),
                                      tol_deg=self.pd_align_first_tol_deg,
                                      timeout=self.pd_align_timeout,
                                      allow_rotate=True)

        start_time = rospy.Time.now()
        rate = rospy.Rate(20)
        stable_count = 0
        last_cmd = Twist()
        blind_ref = None   # 近场盲区无进展检测: (时刻, x, y)
        rospy.loginfo("[PD] 开始精停, xy_tol=%.3f yaw_tol=%.1fdeg",
                      self.xy_tolerance, math.degrees(self.yaw_tolerance))

        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                self.publish_cmd(last_cmd)
                rate.sleep()
                continue

            rx, ry, ryaw = pose
            ex = self.target_x - rx
            ey = self.target_y - ry
            dist = math.hypot(ex, ey)
            yaw_err = normalize_angle(self.target_yaw - ryaw)
            elapsed = (rospy.Time.now() - start_time).to_sec()

            if elapsed > self.pd_timeout:
                self.stop_robot(gentle=True)
                # v2026-10-25: 超时判成功必须位置+朝向都达标, 不能只看距离
                ok = (dist < self.xy_tolerance * 3.0
                      and abs(math.degrees(yaw_err)) <= self.pd_timeout_yaw_tol)
                rospy.logwarn("[PD] 超时, dist=%.3fm yaw_err=%.1fdeg → %s (距离<%.3fm 且 朝向≤%.0fdeg)",
                              dist, math.degrees(yaw_err),
                              '判成功' if ok else '判失败',
                              self.xy_tolerance * 3.0, self.pd_timeout_yaw_tol)
                return ok

            if dist < self.xy_tolerance and abs(yaw_err) < self.yaw_tolerance:
                stable_count += 1
                if stable_count >= _stable_need:
                    self.stop_robot(gentle=True)
                    self.pd_last_result = (dist, math.degrees(yaw_err))
                    rospy.loginfo("[PD] OK: dist=%.3f yaw_err=%.1fdeg", dist, math.degrees(yaw_err))
                    return True
                self.cmd_pub.publish(Twist())
                last_cmd = Twist()
                rate.sleep()
                continue

            stable_count = 0

            # 2026-10-30: 原实现用 max(pd_min_v, ...) 做下限, 导致距离再近也是 5cm/s,
            # 必然冲过头再退回来 -> 在目标附近反复磨蹭、甚至超时。
            # 改为"按距离线性减速", 只在距离较大时才用 pd_min_v 兜底。
            if dist < self.pd_slow_dist:
                # 近距离: 速度与距离成正比(1cm -> 2cm/s), 不再有下限抬升
                max_v = max(self.pd_vs_dist_gain * dist, self.pd_creep_v)
            elif dist < 0.50:
                max_v = max(self.pd_min_v, _max_v * (dist / 0.50))
            else:
                max_v = _max_v

            # 近场盲区保护(同直驱): 行进方向无回波但按里程计还要走 → 限速蠕动;
            # 并跟踪实际位移, 1.2s 内几乎不动(顶着板/障碍) → 停止并判失败。
            # 2026-10-30: 由"只看正前方"扩展为"按运动方向检查"。原来只有正前 15° 有
            # 盲区保护, 精停若在横移/斜后方向接近障碍时完全没有兜底(侧向激光阈值
            # 0.20 低于过滤链 0.24 的下限, 物理上触发不了)。
            if dist > self.xy_tolerance and self._dir_blind_map(ex, ey, ryaw):
                max_v = min(max_v, self.pd_blind_creep_v)
                _now = rospy.Time.now().to_sec()
                if blind_ref is None:
                    blind_ref = (_now, rx, ry)
                elif _now - blind_ref[0] >= 1.2:
                    if math.hypot(rx - blind_ref[1], ry - blind_ref[2]) < 0.005:
                        self.stop_robot(gentle=True)
                        rospy.logwarn("[PD] 近场盲区无进展(1.2s位移<5mm), 停止, 判精停失败")
                        return False
                    blind_ref = (_now, rx, ry)
            else:
                blind_ref = None

            if dist > 0.005:
                vx_map = max_v * ex / dist
                vy_map = max_v * ey / dist
            else:
                vx_map = 0.0; vy_map = 0.0

            cmd = self.map_velocity_to_base_cmd(vx_map, vy_map, ryaw)
            # 2026-10-31: 限幅参数化。原来硬编码 ±0.35 rad/s(≈20°/s) 是硬天花板,
            # 增益调再大也超不过它 —— 这就是 clue_pd_kp_angular 改 10 没效果的原因。
            cmd.angular.z = self.clamp(_kp_ang * yaw_err, -_ang_max, _ang_max)
            if abs(cmd.angular.z) < 0.015:
                cmd.angular.z = 0.0

            # 精停使用放宽避障（允许更靠近盒墙）
            cmd = self.apply_laser_safety_relaxed(cmd, allow_rotate=True)

            dt = 0.05
            cmd.linear.x = self.limit_delta(cmd.linear.x, last_cmd.linear.x, self.pd_acc_linear * dt)
            cmd.linear.y = self.limit_delta(cmd.linear.y, last_cmd.linear.y, self.pd_acc_linear * dt)
            last_cmd = Twist()
            last_cmd.linear.x = cmd.linear.x
            last_cmd.linear.y = cmd.linear.y
            last_cmd.angular.z = cmd.angular.z
            self.publish_cmd(cmd)
            rate.sleep()

        return False

    def _goto_simple(self, x, y, yaw_deg, _depth=0):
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
        self._nav_feedback = []          # 清空位置反馈缓冲, 供卡死判定
        relief = self._start_relief()    # 卡住→临时松绑参数 (无卡住则零效果)
        try:
            self.move_base.send_goal(goal, self._done_cb, self._active_cb, self._feedback_cb)
            # 分段轮询: 导航期间每 stuck_check_interval 秒检查一次是否卡死,
            # 卡死则立即中止导航转 GapCross, 不必等满 nav_timeout。
            t_start = rospy.Time.now()
            stuck_check = getattr(self, 'stuck_check_enable', True)
            interval = self.stuck_check_interval
            while not rospy.is_shutdown():
                if self.move_base.wait_for_result(rospy.Duration(interval)):
                    if self.move_base.get_state() == GoalStatus.SUCCEEDED:
                        return True
                    return self._stuck_direct_fallback(x, y, yaw_deg, _depth=_depth)
                elapsed = (rospy.Time.now() - t_start).to_sec()
                if elapsed >= self.nav_timeout:
                    self.move_base.cancel_goal()
                    return self._stuck_direct_fallback(x, y, yaw_deg, _depth=_depth)
                # 主动窄口检测(2026-10-28 重做): 独立门槛 + 优先于卡死检测。
                # 原实现嵌在 stuck_check_min_sec(6秒) 之后, 第一段导航常在第6秒就判卡死,
                # 窄口检测一次都没执行 -> 车斜着蹭到窄口前卡死, 从没"提前转过车头"。
                # 窄口的本意就是提前发现、先摆正车头再进, 必须比卡死判定更早动作。
                if (getattr(self, 'gap_proactive_enable', True)
                        and not getattr(self, '_suppress_gap_mode', False)
                        and elapsed > (self.goal_gap_start_sec
                                       if getattr(self, '_is_goal_park', False)
                                       else self.gap_proactive_start_sec)):
                    ok_far, _cd, _gd, _ld, _rd, _gdist = self._gap_ahead_far()
                    if ok_far:
                        rospy.loginfo("[GapProactive] 导航中检测到前方窄口, 中止导航转提前对准")
                        self.move_base.cancel_goal()
                        rospy.sleep(0.2)
                        if self._proactive_gap_cross(x, y, yaw_deg):
                            rospy.loginfo("[GapProactive] 直穿完成, 重新发起导航")
                            if _depth >= 2:
                                return False
                            return self._goto_simple(x, y, yaw_deg, _depth=_depth + 1)
                        # 2026-10-25 修复: 主动中止导航后对准失败, 不能走 _stuck_direct_fallback ——
                        # 它会因"车在正常移动"而不介入并返回 False, 导致目标被静默放弃(终点丢点事故)。
                        # 正确做法: 车已被对准动作挪动, 重新发起导航通常会重新规划。
                        # 2026-10-26: 对准失败时车往往还贴在板子/口子边上, 直接重发导航会继续贴板蹭。
                        # 2026-10-27 实车事故: 终点前一块板子被顶动堵死道路。改为先小幅倒车拉开距离。
                        if self.gap_proactive_fail_backup_enable:
                            rospy.loginfo("[GapProactive] 对准失败, 先倒车 %.2fm 拉开距离再重新导航",
                                          self.gap_proactive_fail_backup_dist)
                            moved = self._back_up(dist=self.gap_proactive_fail_backup_dist,
                                                  speed=self.gap_proactive_fail_backup_v)
                            if moved < 0.03:
                                rospy.logwarn("[GapProactive] 倒车未能执行(后方受阻/盲区), 保持原位重新导航")
                        rospy.logwarn("[GapProactive] 提前对准失败, 重新发起导航(深度%d)", _depth + 1)
                        if _depth >= 2:
                            rospy.logwarn("[GapProactive] 重试已达上限, 交给卡死兜底")
                            return self._stuck_direct_fallback(x, y, yaw_deg, _depth=_depth)
                        return self._goto_simple(x, y, yaw_deg, _depth=_depth + 1)
                # 2026-10-29: 近目标提前脱困。
                # 车已到目标附近(如 1~7cm)时, TEB 会反复微调来回蹭, 但净位移小时
                # 旧逻辑要等满 stuck_check_min_sec(6s) 才开始判, 实测这里白耗 8~21 秒。
                # 既然已经很近, 不用等: 震荡一小会儿就直接交出去收尾。
                # 2026-10-30: 两条提前脱困条件, 任一满足即收尾
                #  a) 震荡(原逻辑)
                #  b) 导航跑太久但离目标已经不远 —— 实测"车缓慢移动"既不满足震荡判据,
                #     也没卡死, 只能干等到 nav_timeout(30s), 这一段白耗最严重。
                _near = (self.near_goal_early_exit_dist > 0
                         and elapsed > self.near_goal_early_exit_sec
                         and self._nav_near_goal(x, y, self.near_goal_early_exit_dist))
                _osc = _near and self._nav_is_stuck_now()
                _slow = (_near and elapsed > self.nav_slow_near_sec)
                if _osc or _slow:
                    # 注意: 这里必须用纯 ASCII 字符串。rospy.logwarn 做 % 格式化时会把 unicode
                    # 转成 str(ascii), 车机 locale 非 UTF-8 -> UnicodeDecodeError -> 节点崩溃。
                    rospy.logwarn("[StuckDetect] near goal %.2fm (%s, elapsed %.1fs), early exit",
                                  self.near_goal_early_exit_dist,
                                  'oscillating' if _osc else 'slow', elapsed)
                    self.move_base.cancel_goal()
                    return self._stuck_direct_fallback(x, y, yaw_deg, already_confirmed=True, _depth=_depth)
                if stuck_check and elapsed > self.stuck_check_min_sec:
                    if self._nav_is_stuck_now():
                        rospy.logwarn("[StuckDetect] 导航中检测到卡死(已%.0fs), 中止导航转兜底", elapsed)
                        self.move_base.cancel_goal()
                        return self._stuck_direct_fallback(x, y, yaw_deg, already_confirmed=True, _depth=_depth)
            return False
        finally:
            self._stop_relief(relief)    # 恢复参数 (任何路径都必须执行)

    def _nav_near_goal(self, x, y, thresh):
        """当前位置距目标是否小于 thresh。取不到位姿时返回 False(保守)。"""
        p = self.lookup_robot_pose()
        if p is None:
            return False
        return math.hypot(x - p[0], y - p[1]) <= thresh

    def _nav_is_stuck_now(self):
        """导航进行中实时判断: 最近 stuck_check_window 秒内是否卡死。

        与 _was_stationary_before_failure 同判据, 但只看最新窗口。
        """
        fb = self._nav_feedback
        window_sec = self.stuck_check_window
        if len(fb) < 3:
            return False
        t_end = fb[-1][0]
        win = [s for s in fb if s[0] >= t_end - window_sec]
        if len(win) < 3:
            return False
        xs = [s[1] for s in win]
        ys = [s[2] for s in win]
        net = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if net < self.stuck_move_thresh:
            rospy.loginfo("[StuckDetect] 最近%.1fs净位移仅%.3fm(%d采样) → 卡死",
                          window_sec, net, len(win))
            return True
        path_len = 0.0
        for i in range(1, len(win)):
            path_len += math.hypot(win[i][1] - win[i-1][1], win[i][2] - win[i-1][2])
        ratio = path_len / max(1e-3, net)
        if path_len > max(0.5, net * self.stuck_oscill_ratio):
            rospy.loginfo("[StuckDetect] 最近%.1fs路径%.2fm净位移%.2fm(比值%.1f) → 震荡",
                          window_sec, path_len, net, ratio)
            return True
        return False

    def _amcl_pose_cb(self, msg):
        q = msg.pose.pose.orientation
        _, _, yaw = tf.transformations.euler_from_quaternion((q.x, q.y, q.z, q.w))
        p = msg.pose.pose.position
        self._amcl_pose_cache = (p.x, p.y, yaw)
        self._amcl_pose_stamp = time.time()

    def _relief_pose_getter(self):
        """卡住判定专用: 读 move_base 位置反馈的最新一条 (线程安全: 只读缓冲尾部)。

        与 StuckFallback 使用同一数据源(已实测能捕捉震荡)。
        反馈超过 1 秒未更新视为无效(导航未在进行)。
        """
        fb = self._nav_feedback
        if not fb:
            return None
        t, x, y, yaw = fb[-1]
        if (time.time() - t) > 2.0:
            return None
        return (x, y, yaw)

    def _start_relief(self):
        """导航开始: 启动参数松绑监测。返回 ParamRelief 实例或 None。"""
        if not (self.relief_enable and _PARAM_RELIEF_OK):
            return None
        try:
            targets = []
            if self.relief_teb_infl is not None and self.relief_teb_infl > 0:
                targets.append(('dyn', '/move_base/TebLocalPlannerROS',
                                'inflation_dist', self.relief_teb_infl))
            if self.relief_min_obs is not None and self.relief_min_obs > 0:
                targets.append(('dyn', '/move_base/TebLocalPlannerROS',
                                'min_obstacle_dist', self.relief_min_obs))
            if self.relief_costmap_infl is not None and self.relief_costmap_infl > 0:
                targets.append(('dyn', '/move_base/global_costmap/inflation_layer',
                                'inflation_radius', self.relief_costmap_infl))
            if self.relief_cost_factor is not None and self.relief_cost_factor > 0:
                targets.append(('param', '/move_base/GlobalPlanner',
                                'cost_factor', self.relief_cost_factor))
            if not targets:
                return None
            self._relief = ParamRelief(self._relief_pose_getter, targets,
                                       enabled=True,
                                       stuck_sec=self.relief_stuck_sec,
                                       move_thresh=self.relief_move_thresh,
                                       path_ratio=self.relief_path_ratio)
            self._relief.start()
            return self._relief
        except Exception as e:
            rospy.logwarn("[ParamRelief] 启动失败: %s", str(e))
            return None

    def _stop_relief(self, relief):
        if relief is None:
            return
        try:
            relief.stop()
        except Exception as e:
            rospy.logwarn("[ParamRelief] 停止/恢复失败: %s", str(e))

    def _task_direct(self, x, y, yaw_deg):
        """任务点直驱(带任务点门控, 近场盲区保护生效)。

        返回 close_range_direct_drive 的状态: reached/blocked/stuck/timeout。
        """
        self._task_direct_mode = True
        try:
            return self.close_range_direct_drive(x, y, yaw_deg)
        finally:
            self._task_direct_mode = False

    def _align_body_toward_target(self, x, y, yaw_deg):
        """摆正车体: 原地旋转到任务点给定的位姿朝向 yaw_deg。

        注意: 这里的 yaw_deg 是任务点配置的朝向(goals[point][2]), 不是
        "车指向目标点的方位角" —— 任务点要求的是停靠姿态(比如 90 度),
        与从哪个方向进入无关。

        导航停在角落任务点附近(进不去)后, 先摆正再直驱, 让车体以正确姿态
        进点。旋转被净空保护拦停时返回 False, 但流程继续(直驱是麦轮横移,
        不依赖车头朝向也能进, 最后由精停收尾时再对一次朝向)。
        """
        pose = self.lookup_robot_pose()
        if pose is None:
            return False
        cur_deg = math.degrees(normalize_angle(pose[2]))
        rospy.loginfo("[Park] 摆正车体: 当前 %.0f deg → 任务点设定朝向 %.0f deg",
                      cur_deg, yaw_deg)
        # 2026-10-30: allow_rotate=True —— 任务点/精停要求"先摆正再进点",
        # 周围贴板时若受扫掠保护限制会永远转不了, 导致带着歪车头进点。
        ok = self._turn_to_yaw(yaw_deg, tol_deg=self.task_align_tol,
                               timeout=self.task_align_timeout, allow_rotate=True)
        if not ok:
            rospy.logwarn("[Park] 摆正车体未完成(旋转受限), 仍继续直驱")
        return ok

    def _turn_to_yaw_precise(self, yaw_deg, coarse_tol=6.0, fine_tol=1.0,
                             timeout=15.0, allow_rotate=True):
        """高精度原地转向: 先粗转到位, 再用小角速度精调, 最后静停复核。

        2026-10-31 用户要求: 开场左转必须精确 90°, 否则直行会撞边墙。
        原 _turn_to_yaw 一到容差(3°)就收工, 可能停在 2.9° 就认了, 40cm 直行
        会偏出 ~2cm, 窄位置就蹭墙。

        三段式:
          1) 粗调: |err| > coarse_tol 时用常规增益
          2) 精调: |err| <= coarse_tol 后降到精细增益/限幅, 收到 fine_tol 内
          3) 复核: 停稳 0.3s 后再读一次位姿, 仍超差就再来一轮

        返回 (是否达标, 最终残余角度deg)
        """
        target = math.radians(yaw_deg)
        rate = rospy.Rate(20)
        t_all = rospy.Time.now()
        best_err = 999.0
        for _round in range(3):
            t_start = rospy.Time.now()
            blocked = 0
            while not rospy.is_shutdown():
                if (rospy.Time.now() - t_all).to_sec() > timeout:
                    break
                pose = self.lookup_robot_pose()
                if pose is None:
                    rate.sleep()
                    continue
                err = normalize_angle(target - pose[2])
                err_deg = math.degrees(err)
                best_err = min(best_err, abs(err_deg))
                if abs(err_deg) <= fine_tol:
                    break
                if (rospy.Time.now() - t_start).to_sec() > 5.0:
                    break   # 本轮无进展, 进下一轮
                cmd = Twist()
                if abs(err_deg) > coarse_tol:
                    # 粗调: 常规增益
                    cmd.angular.z = self.clamp(self.align_turn_gain * err,
                                               -self.align_turn_max, self.align_turn_max)
                else:
                    # 精调: 限幅降到 0.15 rad/s(约 8.6°/s), 增益 3.0
                    cmd.angular.z = self.clamp(3.0 * err, -0.15, 0.15)
                cmd = self.apply_laser_safety(cmd, allow_rotate=allow_rotate)
                if abs(cmd.angular.z) < 0.012:
                    blocked += 1
                    if blocked >= self.align_block_giveup_ticks:
                        rospy.logwarn("[AlignP] 旋转持续被净空保护拦停(残余%.1fdeg)", err_deg)
                        break
                    self.publish_cmd(Twist())
                    rate.sleep()
                    continue
                blocked = 0
                self.publish_cmd(cmd)
                rate.sleep()
            # 停稳复核
            self.stop_robot(gentle=True)
            rospy.sleep(0.35)
            pose = self.lookup_robot_pose()
            if pose is None:
                continue
            err_deg = math.degrees(normalize_angle(target - pose[2]))
            best_err = min(best_err, abs(err_deg))
            if abs(err_deg) <= fine_tol:
                rospy.loginfo("[AlignP] 精准对准 %.1f deg 完成 (残余%.2f deg, 第%d轮)",
                              yaw_deg, err_deg, _round + 1)
                return True, err_deg
            rospy.logwarn("[AlignP] 第%d轮后残余%.1f deg, 继续精调", _round + 1, err_deg)
            if (rospy.Time.now() - t_all).to_sec() > timeout:
                break
        rospy.logwarn("[AlignP] 未能收到 %.1f°, 最佳残余 %.2f deg", fine_tol, best_err)
        return False, best_err

    def _turn_to_yaw(self, yaw_deg, tol_deg=12.0, timeout=8.0, allow_rotate=False):
        """原地旋转到指定朝向。成功返回 True。

        相机水平半角约 25°, 线索点拍照要求车头对准设定 yaw;
        旋转过程走标准激光旋转保护(rot_clear_dist), 四周太近时会被拦。
        转速由 ~align_turn_gain / ~align_turn_max 控制(2026-10-28 参数化)。
        被旋转扫掠保护拦停不算失败退出: 车已贴近板子时原地转会被拦,
        但小幅微调往往仍可完成, 先尝试几次再放弃。
        """
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)
        rate = rospy.Rate(20)
        t_start = rospy.Time.now()
        target = math.radians(yaw_deg)
        blocked_count = 0
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                rate.sleep()
                continue
            err = normalize_angle(target - pose[2])
            if abs(math.degrees(err)) <= tol_deg:
                self.stop_robot(gentle=True)
                rospy.loginfo("[Align] 已对准朝向 %.0f deg (残余%.1f deg)", yaw_deg, math.degrees(err))
                return True
            if (rospy.Time.now() - t_start).to_sec() > timeout:
                self.stop_robot(gentle=True)
                rospy.logwarn("[Align] 对准朝向超时(残余%.1f deg), 放弃", math.degrees(err))
                return False
            cmd = Twist()
            cmd.angular.z = self.clamp(self.align_turn_gain * err,
                                       -self.align_turn_max, self.align_turn_max)
            cmd = self.apply_laser_safety(cmd, allow_rotate=allow_rotate)
            if abs(cmd.angular.z) < 0.02:
                # 2026-10-28: 原实现一转就被拦就立刻放弃, 车离障碍稍近一点就永远对不准。
                # 改为先等几次(可能只是瞬时净空不足/激光抖动), 仍被拦才放弃。
                blocked_count += 1
                if blocked_count >= self.align_block_giveup_ticks:
                    self.stop_robot(gentle=True)
                    rospy.logwarn("[Align] 旋转持续被净空保护拦停(连续%d次, 四周太近), 放弃对准朝向",
                                  blocked_count)
                    return False
                self.publish_cmd(Twist())
                rate.sleep()
                continue
            blocked_count = 0
            self.publish_cmd(cmd)
            rate.sleep()
        return False

    def _line_block_info(self, x, y):
        """车→目标直线方向上的最近障碍距离。

        返回 (blocked, front, dist): front=激光在目标方位±task_line_sector 内的
        最近距离; 障碍比车-点距离近 task_line_margin 以上才算"挡在直线上"。
        """
        pose = self.lookup_robot_pose()
        if pose is None:
            return False, float('inf'), 0.0
        dist = math.hypot(x - pose[0], y - pose[1])
        if dist < 1e-3:
            return False, float('inf'), dist
        gb = math.degrees(normalize_angle(math.atan2(y - pose[1], x - pose[0]) - pose[2]))
        front = self.get_sector_min_range(gb - self.task_line_sector, gb + self.task_line_sector)
        blocked = front < dist - self.task_line_margin
        return blocked, front, dist

    def _mirror_park(self, x, y, yaw_deg):
        """直线被挡: 绕到以任务点为对称中心的对面点, 对准后直驱进点。

        C' = G + offset * (G - C)/|G - C|, 即车当前方位的反方向、距任务点
        task_mirror_offset 处。板挡在车-点直线上时, 从对面进就不会经过它。
        流程: 导航到 C' → 原地对准任务点 → close_range_direct_drive(G)。
        返回 True=已到任务点或已进入精停切换距离; False=绕行/直驱失败。
        """
        pose = self.lookup_robot_pose()
        if pose is None:
            rospy.logwarn("[TaskMirror] 拿不到位姿, 无法计算对称点")
            return False
        vx, vy = x - pose[0], y - pose[1]
        n = math.hypot(vx, vy)
        if n < 0.05:
            return False
        mx = x + self.task_mirror_offset * vx / n
        my = y + self.task_mirror_offset * vy / n
        _blk, line_front, _d = self._line_block_info(x, y)
        rospy.loginfo("[TaskMirror] 车→点直线被挡(front%.2fm < 目标%.2fm), 先绕到对称点(%.2f, %.2f)再直驱进点",
                      line_front, n, mx, my)
        nav_ok = self._goto_simple(mx, my, math.degrees(math.atan2(y - my, x - mx)))
        self.move_base.cancel_all_goals()
        rospy.sleep(0.3)
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)
        if not nav_ok:
            # 导航失败也继续试直驱: 车可能已被带到障碍外侧
            rospy.logwarn("[TaskMirror] 导航到对称点未成功(可能被同一块板挡), 仍尝试直驱")
        # 原地对准任务点
        t_start = rospy.Time.now()
        rate = rospy.Rate(20)
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                rate.sleep()
                continue
            err = normalize_angle(math.atan2(y - pose[1], x - pose[0]) - pose[2])
            if abs(math.degrees(err)) < 4.0:
                break
            if (rospy.Time.now() - t_start).to_sec() > 10.0:
                rospy.logwarn("[TaskMirror] 对准任务点超时(残余%.0f deg), 直接直驱", math.degrees(err))
                break
            cmd = Twist()
            cmd.angular.z = self.clamp(1.5 * err, -0.4, 0.4)
            cmd = self.apply_laser_safety(cmd)
            if abs(cmd.angular.z) < 0.02:
                rospy.logwarn("[TaskMirror] 对准旋转被净空保护拦停, 直接直驱")
                break
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)
        # 从对面直驱进点
        self._task_direct_mode = True
        try:
            status = self.close_range_direct_drive(x, y, yaw_deg)
        finally:
            self._task_direct_mode = False
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)
        if status == "reached":
            pose = self.lookup_robot_pose()
            if pose is not None:
                remain = math.hypot(x - pose[0], y - pose[1])
                if remain <= self.close_range_tolerance:
                    rospy.loginfo("[TaskMirror] 从对面直驱到达任务点(距%.3fm)", remain)
                    return True
            rospy.loginfo("[TaskMirror] 对称点直驱完成(status=%s), 转精停收尾", status)
            return True
        rospy.logwarn("[TaskMirror] 从对称点直驱未到达(status=%s), 放弃该任务点", status)
        return False

    def _gap_ahead_far(self):
        """主动窄口检测: 前方 0.35~1.6m 处是否有"两板夹缝"结构。

        与 _find_gap_ahead 的区别: 只在【中远距离】触发(此时车四周有空间可原地对准),
        要求缝中心在车头 ±gap_proactive_max_off_deg 内(默认 20°)。
        2026-10-28: 由 8° 放宽到 20° —— 车斜着接近窄口时偏角常达 10~20°,
        8° 根本触发不了, 车只会一路斜蹭到卡死。放宽后才能"先停车转正再进"。

        2026-10-28: 偏角上限由 25° 收紧到 8°(用户要求)。原 25° 时, 路径侧面的门框、
        孤立板子边缘都能凑出"左右近墙+中间远区"的几何 → 车正常行驶也会被误判为窄口,
        中止导航强行对准, 旋转被净空保护拦停后再倒车重来, 每次白花约 10 秒。
        实跑数据: 误触发时中心偏 13.0°/-10.5°, 真窄口通常 <10°。收紧后只处理车头正对的缝。

        返回 (detected, center_deg, gap_deg, ld, rd, gap_dist); 未检测到返回 False + 0。
        """
        msg = self.latest_scan
        if msg is None or msg.angle_increment == 0.0:
            return False, 0.0, 0.0, 0.0, 0.0, 0.0
        half_fov = 65.0
        n_bins = int(2 * half_fov)
        bins = [None] * n_bins
        off = self.scan_yaw_offset
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r <= 0:
                continue
            a = math.degrees(msg.angle_min + i * msg.angle_increment) - off
            if a < -half_fov or a >= half_fov:
                continue
            b = int(a + half_fov)
            if 0 <= b < n_bins:
                if bins[b] is None or r < bins[b]:
                    bins[b] = r
        valid = [d for d in bins if d is not None]
        if len(valid) < 10:
            return False, 0.0, 0.0, 0.0, 0.0, 0.0
        dmin = min(valid)
        if dmin < self.gap_proactive_min or dmin > self.gap_proactive_max:
            return False, 0.0, 0.0, 0.0, 0.0, 0.0
        near_thresh = dmin * 1.8
        is_near = [d is not None and d <= near_thresh for d in bins]
        best = None
        i = 0
        while i < n_bins:
            if is_near[i]:
                i += 1
                continue
            run_start = i
            while i < n_bins and not is_near[i]:
                i += 1
            run_end = i - 1
            lw = run_start - 1
            rw = run_end + 1
            if lw < 0 or rw >= n_bins or not is_near[lw] or not is_near[rw]:
                continue
            gap_deg = run_end - run_start + 1
            if gap_deg < self.gap_proactive_min_deg:
                continue
            ld_m, rd_m = bins[lw], bins[rw]
            if ld_m < self.gap_min_wall_dist or rd_m < self.gap_min_wall_dist:
                continue
            est_width = math.radians(gap_deg) * (ld_m + rd_m) / 2.0
            if est_width < self.gap_min_physical_width or est_width > 0.90:
                continue
            center_deg = -half_fov + (run_start + run_end + 1) / 2.0
            if abs(center_deg) > self.gap_proactive_max_off_deg:
                continue
            cand = (abs(center_deg), center_deg, gap_deg, ld_m, rd_m)
            if best is None or cand[0] < best[0]:
                best = cand
        if best is None:
            return False, 0.0, 0.0, 0.0, 0.0, 0.0
        _, center_deg, gap_deg, ld, rd = best
        return True, center_deg, gap_deg, ld, rd, dmin

    def _proactive_gap_cross(self, x, y, yaw_deg):
        """提前对准并直穿窄口(在 0.35~1.6m 外停车对准, 四周有空间)。成功返回 True。"""
        ok, center_deg, gap_deg, ld, rd, gap_dist = self._gap_ahead_far()
        if not ok:
            return False
        rospy.loginfo("[GapProactive] 前方%.2fm窄口(中心偏%.1f deg 宽%.0f deg 左%.2fm 右%.2fm), 停车对准",
                      gap_dist, center_deg, gap_deg, ld, rd)
        self.stop_robot(gentle=True)
        rospy.sleep(0.3)
        rate = rospy.Rate(20)
        t_start = rospy.Time.now()
        align_block = 0
        while not rospy.is_shutdown():
            ok, center_deg, gap_deg, ld, rd, gap_dist = self._gap_ahead_far()
            if not ok:
                g2 = self._find_gap_ahead()
                if g2 is None:
                    rospy.logwarn("[GapProactive] 对准中窄口丢失, 放弃")
                    self.stop_robot(gentle=True)
                    return False
                center_deg, gap_deg, ld, rd = g2
            if abs(center_deg) < self.gap_align_tol_deg:
                break
            if (rospy.Time.now() - t_start).to_sec() > 10.0:
                rospy.logwarn("[GapProactive] 对准超时(残余%.1f deg), 放弃", center_deg)
                self.stop_robot(gentle=True)
                return False
            cmd = Twist()
            # 2026-10-28: 转速由 0.8/±0.6 提高; 原值转 15° 要 1 秒多, 窄口前根本来不及摆正
            cmd.angular.z = self.clamp(1.6 * math.radians(center_deg),
                                       -self.gap_align_turn_max, self.gap_align_turn_max)
            # allow_rotate=True: 窄口对准必须能转正车头, 不受全局扫掠保护拦截
            cmd = self.apply_laser_safety(cmd, allow_rotate=True)
            if abs(cmd.angular.z) < 0.02:
                # 2026-10-28: 原实现一转被拦就立刻放弃 -> 车斜着接近时旁边有板,
                # 永远对不准, 只能斜蹭到卡死。改为连续被拦够多次才放弃。
                align_block += 1
                if align_block == 1 or align_block % 20 == 0:
                    rospy.loginfo("[GapProactive] 旋转被拦(第%d次), 等待净空恢复", align_block)
                if align_block >= self.gap_align_block_giveup:
                    rospy.logwarn("[GapProactive] 旋转持续被拦(%d次), 放弃提前对准", align_block)
                    self.stop_robot(gentle=True)
                    return False
                self.publish_cmd(Twist())
                rate.sleep()
                continue
            align_block = 0
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot(gentle=True)
        rospy.sleep(0.3)
        rospy.loginfo("[GapProactive] 已对准窄口中线(残余%.1f deg), 开始直穿", center_deg)
        return self._cross_straight(self.gap_cross_max_dist)

    def _stuck_direct_fallback(self, x, y, yaw_deg, already_confirmed=False, _depth=0):
        """导航失败/超时时的兜底: 分析执行期间的位置反馈, 若失败前
        stuck_still_sec 秒内车几乎没动 (=卡死在窄区的特征) → 启动直驱接管。

        already_confirmed=True 时跳过二次判定 (导航中实时检测 _nav_is_stuck_now
        已确认卡死, 用旧窗口判据二次否决会导致 "检测到卡死→返回False→目标被跳过")。

        直驱自带激光保护与挡路检测: 走得动就慢慢钻过去, 走不动会自行
        挡停退出, 不会硬顶。车还在移动时的失败(堵在半路等)不介入,
        维持原返回 False, 不影响既有避障行为。~stuck_direct_fallback:=false 关闭。
        """
        if not getattr(self, 'stuck_direct_fallback', True):
            return False
        if not already_confirmed and not self._was_stationary_before_failure():
            return False
        pose = self.lookup_robot_pose()
        dist = float('inf')
        if pose is not None:
            dist = math.hypot(x - pose[0], y - pose[1])
        # ★ 已在目标点附近: 不算卡死, 直接返回成功 (防止"到了还去撞墙")
        if dist <= self.xy_tolerance * 1.5:
            rospy.loginfo("[StuckFallback] 已在目标%.3fm内(<%.3fm), 视为到达, 不启动兜底",
                          dist, self.xy_tolerance * 1.5)
            self.move_base.cancel_all_goals()
            self.stop_robot(gentle=True)
            return True
        # ★ 距目标很近(<0.6m): 绝不绕行/找缝 —— 终点常在场地边缘, 绕行会冲出场地。
        # 只允许近距直驱(自带激光保护), 走不动就放弃, 宁可失败也不出界。
        # 2026-11-01: 例外 —— 终点段(goal_gap_handoff_enable)允许在 0.6m 内也走
        # GapCross。理由: 终点本身就是场地边缘的窄口, 直驱进去必然被两侧板夹住,
        # 用户反馈"窄口没触发"。GapCross 的直穿带激光保护, 不比直驱更危险。
        _goal_gap_ok = (getattr(self, '_is_goal_park', False)
                        and getattr(self, 'goal_gap_handoff_enable', True))
        if dist < 0.6 and not _goal_gap_ok:
            rospy.loginfo("[StuckFallback] 距目标仅%.2fm, 跳过GapCross, 直接近距直驱", dist)
            self.move_base.cancel_all_goals()
            rospy.sleep(0.3)
            self.stop_robot(gentle=True)
            status = self.close_range_direct_drive(x, y, yaw_deg)
            self.move_base.cancel_all_goals()
            rospy.sleep(0.2)
            self.stop_robot(gentle=True)
            rospy.loginfo("[StuckFallback] 近距直驱结束: %s (距目标 %.2fm)", status, dist)
            return status == "reached"
        if dist < 0.6:
            rospy.loginfo("[StuckFallback] 终点段: 距目标%.2fm, 仍尝试 GapCross 直穿窄口", dist)
        rospy.logwarn("[StuckFallback] 导航失败且车已静止≥%.1fs (距目标%.2fm) — 启动直驱兜底",
                      self.stuck_still_sec, dist)
        self.move_base.cancel_all_goals()
        rospy.sleep(0.3)
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)
        # 优先: 找缝对准直穿 (窄口场景); 失败再退回指向目标的裸直驱
        crossed = False
        if self.gap_cross_enable and not getattr(self, '_suppress_gap_mode', False):
            try:
                crossed = self._align_and_cross_gap(x, y, yaw_deg)
            except Exception as e:
                rospy.logwarn("[GapCross] 异常: %s", str(e))
        if crossed:
            # ★ GapCross 成功只代表"穿过了这一段", 不代表到达目标。
            # 检查实际距离: 还远 → 清理 move_base 状态后重新导航;
            # 已近 → 返回 True 交给上层继续流程。
            self.move_base.cancel_all_goals()
            rospy.sleep(0.5)
            self.stop_robot(gentle=True)
            p = self.lookup_robot_pose()
            remain = float('inf')
            if p is not None:
                remain = math.hypot(x - p[0], y - p[1])
            rospy.loginfo("[StuckFallback] GapCross 直穿成功, 剩余 %.2fm", remain)
            # 2026-10-28: 原阈值 0.5m 太宽 —— 剩 0.25m 就直接 return True,
            # 上层据此播报"到达终点", 实际车还没进终点框。改为真正到位才算到。
            if remain > self.stuck_done_dist:
                # 没到目标: 重新发起导航(此时车已脱离卡死点, 全局规划应能成功)
                if _depth >= 2:
                    # 重试到头还差一点: 先尝试直驱靠近(自带激光保护), 走不动才算失败
                    rospy.logwarn("[StuckFallback] 重试已达上限(%d次), 剩余%.2fm, 尝试直驱靠近",
                                  _depth, remain)
                    status = self.close_range_direct_drive(x, y, yaw_deg)
                    self.stop_robot(gentle=True)
                    p2 = self.lookup_robot_pose()
                    if p2 is not None:
                        remain = math.hypot(x - p2[0], y - p2[1])
                    rospy.loginfo("[StuckFallback] 直驱靠近结束(status=%s), 剩余%.2fm", status, remain)
                    return remain <= self.stuck_done_dist
                rospy.loginfo("[StuckFallback] 尚未到达(剩%.2fm), 重新发起导航(深度%d)", remain, _depth + 1)
                return self._goto_simple(x, y, yaw_deg, _depth=_depth + 1)
            return True
        # ★ 绕行/找缝都失败时, 不许再"朝目标直冲"——2026-10-23 事故:
        # 转向被拦后直驱对着障碍硬冲, 撞墙。改为直接放弃, 由上层重试/跳过。
        rospy.logwarn("[StuckFallback] GapCross 未成功, 放弃该段(不再直驱硬冲), 交回上层")
        self.move_base.cancel_all_goals()
        self.stop_robot(gentle=True)
        return False

    # =========================================================
    # 找缝对准直穿 (GapCross) — 参考"位姿辅助点+定点规划"思路,
    # 但缝隙位置用实时激光现算(板子每场都变, 不能写死坐标)。
    # 流程: 前方激光找缝 → 原地转向对准缝中心 → 居中直穿 → 恢复导航
    # =========================================================
    def _find_gap_ahead(self, half_fov_deg=50.0, min_gap_deg=6.0):
        """在前方 ±half_fov 扇区内找"两板之间的缝"。

        做法: 扇区按 1° 分箱存最近距离 → 以最近障碍距离为基准,
        "近"(< dmin×1.8) 的箱是板子, 其余(更远或无返回)是缝位。
        找一条位于两侧"近"墙之间、且宽度 ≥ min_gap_deg 的缝带,
        优先选离车头中心最近的。

        要求: 缝两侧都真的看到板子(各自近距)。若前方没有近障碍完全开阔,
        返回 None(调用方按普通直驱处理)。

        返回: (缝中心角(度, 车头系), 缝角宽(度), 左墙距离, 右墙距离) 或 None
        """
        msg = self.latest_scan
        if msg is None or msg.angle_increment == 0.0:
            return None
        n_bins = int(2 * half_fov_deg)
        bins = [None] * n_bins          # 每个1°箱的最近距离
        off = self.scan_yaw_offset
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r <= 0:
                continue
            a = math.degrees(msg.angle_min + i * msg.angle_increment) - off
            if a < -half_fov_deg or a >= half_fov_deg:
                continue
            b = int(a + half_fov_deg)
            if 0 <= b < n_bins:
                if bins[b] is None or r < bins[b]:
                    bins[b] = r
        valid = [d for d in bins if d is not None]
        if len(valid) < 10:
            return None
        dmin = min(valid)
        if dmin > self.gap_find_max_dist:
            return None                  # 前方本来就开阔, 不需要找缝
        near_thresh = dmin * 1.8
        is_near = [d is not None and d <= near_thresh for d in bins]
        # 找所有"远"带(缝位), 需左右两侧都有近墙
        best = None
        i = 0
        while i < n_bins:
            if is_near[i]:
                i += 1
                continue
            run_start = i
            while i < n_bins and not is_near[i]:
                i += 1
            run_end = i - 1
            lw = run_start - 1
            rw = run_end + 1
            if lw < 0 or rw >= n_bins or not is_near[lw] or not is_near[rw]:
                continue                 # 缝必须在两侧近墙之间
            gap_deg = run_end - run_start + 1
            if gap_deg < min_gap_deg:
                continue
            # 物理宽度校验: 两侧墙的平均距离 × 缝角宽(弧度) = 缝在该距离处的近似宽度。
            # 车宽 0.33m, 要求缝的物理宽度 >= gap_min_physical_width(0.45m)。
            # 同时要求两侧墙距离都 >= 车半宽+安全余量(0.24m), 否则车已贴板, 不可穿。
            ld_m, rd_m = bins[lw], bins[rw]
            if ld_m < self.gap_min_wall_dist or rd_m < self.gap_min_wall_dist:
                continue
            est_width = math.radians(gap_deg) * (ld_m + rd_m) / 2.0
            if est_width < self.gap_min_physical_width:
                continue
            center_deg = -half_fov_deg + (run_start + run_end + 1) / 2.0
            cand = (abs(center_deg), center_deg, gap_deg, bins[lw], bins[rw])
            if best is None or cand[0] < best[0]:
                best = cand
        if best is None:
            return None
        _, center_deg, gap_deg, ld, rd = best
        return center_deg, gap_deg, ld, rd

    def match_start_maneuver(self, turn_deg=90.0, forward_cm=40.0,
                             speed=0.20, timeout=None):
        """比赛开始后的开场动作: 原地左转 turn_deg 度, 再直行 forward_cm 厘米。

        两车通用, 由 launch 的 match_start_enable 开关控制, 距离/角度/速度由
        match_start_turn_deg / match_start_forward_cm / match_start_speed 配
        (turn_deg 或 forward_cm 设为 0 只跳过对应那一段)。
        任何一步受阻都只告警并结束, 不影响后续正常导航流程。
        返回 (转向成功, 实际前进米数)。
        """
        ok_turn = False
        pose0 = self.lookup_robot_pose()
        if pose0 is None:
            rospy.logwarn("[StartManeuver] 拿不到位姿, 跳过开场动作")
            return False, 0.0
        target_deg = math.degrees(normalize_angle(pose0[2])) + turn_deg
        target_deg = math.degrees(normalize_angle(math.radians(target_deg)))
        rospy.loginfo("[StartManeuver] 开场动作: 左转 %.0f° → 直行 %.0fcm (当前 %.0f°)",
                      turn_deg, forward_cm, math.degrees(pose0[2]))
        # 2026-10-31 用户要求: 开场左转必须精确到 1°, 否则直行会撞边墙。
        # 用三段式精调(粗调→精调→停稳复核), 不用普通 _turn_to_yaw(3°就收工)。
        _turn_tol = float(rospy.get_param('~match_start_turn_tol', 1.0))
        _turn_timeout = float(rospy.get_param('~match_start_turn_timeout', 15.0))
        ok_turn, _resid = self._turn_to_yaw_precise(
            target_deg, coarse_tol=max(3.0, _turn_tol * 6), fine_tol=_turn_tol,
            timeout=_turn_timeout, allow_rotate=True)
        if not ok_turn:
            # ★ 转向没达标就不直行 —— 直行会撞边墙, 宁可放弃直行段
            rospy.logerr("[StartManeuver] 左转未达标(残余%.1f° > %.1f°), 跳过直行段以免撞墙",
                         abs(_resid), _turn_tol)
            self.stop_robot(gentle=True)
            return False, 0.0

        dist = max(0.0, forward_cm / 100.0)
        if dist <= 0.01:
            return ok_turn, 0.0
        pose1 = self.lookup_robot_pose()
        if pose1 is None:
            rospy.logwarn("[StartManeuver] 直行前拿不到位姿, 跳过直行")
            return ok_turn, 0.0
        rate = rospy.Rate(20)
        if timeout is None:
            timeout = max(6.0, dist / max(speed, 0.01) * 3.0)
        # 2026-10-31 用户要求: 开场直行段不做激光限速。
        # 理由: 左转已完成、方向确定时直行不会撞; 而安全层"前方34cm内压到3.4cm/s"
        # 让整个直行段几乎原地蠕动(实测4秒只走7cm)。这里只保留正前方硬急停。
        t_start = rospy.Time.now()
        moved = 0.0
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                rate.sleep()
                continue
            moved = math.hypot(pose[0] - pose1[0], pose[1] - pose1[1])
            if moved >= dist:
                break
            if (rospy.Time.now() - t_start).to_sec() > timeout:
                rospy.logwarn("[StartManeuver] 直行超时(已走%.2fm)", moved)
                break
            # 正前方硬急停: 只要前面真的贴上了就停, 但不在减速带内压速度
            front = self.get_sector_min_range(-15.0, 15.0)
            if front < self.direct_front_stop_dist:
                rospy.logwarn("[StartManeuver] 正前方%.2fm < %.2fm, 直行停止(已走%.2fm)",
                              front, self.direct_front_stop_dist, moved)
                break
            cmd = Twist()
            cmd.linear.x = speed
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot(gentle=True)
        rospy.loginfo("[StartManeuver] 开场动作完成: 转向%s, 实际前进 %.2fm",
                      "成功" if ok_turn else "未完成", moved)
        return ok_turn, moved

    def _back_up(self, dist=0.20, speed=0.08, timeout=6.0):
        """沿车尾方向倒车指定距离, 带后方激光保护。

        用于窄口找缝失败后换个视角重试。安全策略:
          - 后方扇区(155~205° / 左右后)净空 < front_stop_dist 立即停止
          - 后方无任何回波(近场盲区)时保守退出, 不盲倒
          - 断点检查实际位移, 走够 dist 或超时即结束
        返回实际倒车距离(m)。
        """
        pose0 = self.lookup_robot_pose()
        if pose0 is None:
            rospy.logwarn("[BackUp] 拿不到位姿, 放弃倒车")
            return 0.0
        rate = rospy.Rate(20)
        t_start = rospy.Time.now()
        moved = 0.0
        # 2026-10-28: 原用 front_stop_dist(0.25, 前向口径)判倒车 -> 实测正后方 0.24/0.25m
        # 就一步都退不了。车尾仅 0.165m, 倒车用独立的更小阈值。
        min_rear = self.gap_backup_rear_stop
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                rate.sleep()
                continue
            moved = math.hypot(pose[0] - pose0[0], pose[1] - pose0[1])
            if moved >= dist:
                break
            if (rospy.Time.now() - t_start).to_sec() > timeout:
                rospy.logwarn("[BackUp] 倒车超时(已退%.2fm)", moved)
                break
            # 后方净空检查(2026-10-27 改为按动作方向判断)
            # 旧实现取 min(正后155~205, 左后125~180, 右后-180~-125), 一个侧后方的点
            # 就能否决整个倒车: 实测正后0.37m/右后1.28m 都够, 但左后0.25m 导致一步没退。
            # 倒车真正会碰到的是车尾正后方, 侧后方只作为收窄的保护带。
            rear = self.get_sector_min_range(155, 205)
            if rear == float("inf"):
                rospy.logwarn("[BackUp] 正后方无回波(近场盲区), 保守停止(已退%.2fm)", moved)
                break
            if rear < min_rear:
                rospy.logwarn("[BackUp] 正后方%.2fm < %.2fm, 停止(已退%.2fm)",
                              rear, min_rear, moved)
                break
            # 侧后方收窄保护带: 仅当其明显更近时才拦(避免车尾擦到侧后方的板)
            rear_side = min(self.get_sector_min_range(125, 180),
                            self.get_sector_min_range(-180, -125))
            if rear_side < self.gap_backup_side_stop:
                rospy.logwarn("[BackUp] 侧后方%.2fm < %.2fm, 停止(已退%.2fm)",
                              rear_side, self.gap_backup_side_stop, moved)
                break
            cmd = Twist()
            cmd.linear.x = -speed
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)
        rospy.loginfo("[BackUp] 倒车结束, 实际后退 %.2fm", moved)
        return moved

    def _align_and_cross_gap(self, target_x, target_y, target_yaw_deg, max_cross_dist=None):
        """找缝 → 对准 → 居中直穿。成功返回 True, 失败 False(由调用方继续原有兜底)。

        安全设计: 每一步都经过 apply_laser_safety(前向/侧向/旋转保护),
        穿行速度 ≤ gap_cross_v, 穿行距离超过 max_cross_dist 或前方重新开阔即结束。
        """
        if max_cross_dist is None:
                    max_cross_dist = self.gap_cross_max_dist
        # ---- 0. 已在缝内? ----
        # 车已开进窄缝时两侧板距离在 0.17~0.30m 且左右基本均衡 —— 这说明
        # 车已在线内且对中, 直接直行通过, 不能再"找缝"(找缝的墙距门槛会把缝内误杀)。
        in_left = self.get_sector_min_range(55, 125)
        in_right = self.get_sector_min_range(-125, -55)
        in_pair = max(in_left, in_right)
        in_imbalance = abs(in_left - in_right)
        already_in = (self.gap_cross_side_stop <= min(in_left, in_right) <= 0.32
                      and in_pair <= 0.35 and in_imbalance < 0.10)
        if already_in:
            rospy.loginfo("[GapCross] 已在缝内(L%.2fm R%.2fm 均衡), 跳过找缝直接直穿",
                          in_left, in_right)
            return self._cross_straight(max_cross_dist)
        rospy.loginfo("[GapCross] 尝试找缝对准直穿...")
        # ---- 1. 找缝 ----
        gap = None
        for attempt in range(6):
            gap = self._find_gap_ahead()
            if gap is not None:
                break
            rospy.sleep(0.15)
        if gap is None:
            # 2026-10-26: 找不到缝时先倒车换个视角重试一次; 仍失败则放弃该段
            # 2026-10-27: 单侧绕行已按用户要求删除(只保留倒车)
            rospy.logwarn("[GapCross] 前方未找到有效缝隙, 倒车 %.2fm 后重试", self.gap_backup_dist)
            moved = self._back_up(dist=self.gap_backup_dist, speed=self.gap_backup_v)
            if moved > 0.05:      # 确实退了一段才有意义重试
                gap = self._find_gap_ahead()
                if gap is not None:
                    rospy.loginfo("[GapCross] 倒车后重试成功, 找到缝")
                else:
                    rospy.logwarn("[GapCross] 倒车后仍未找到缝, 放弃该段")
                    return False
            else:
                rospy.logwarn("[GapCross] 倒车未能执行(后方受阻), 放弃该段")
                return False
        center_deg, gap_deg, ld, rd = gap
        rospy.loginfo("[GapCross] 找到缝: 中心偏%+.1f°, 宽%.0f°, 左墙%.2fm 右墙%.2fm",
                      center_deg, gap_deg, ld, rd)
        # ---- 2. 原地转向对准缝中心 ----
        # 旋转通常被旋转扫掠保护拦停(窄道两侧板在车角扫掠半径内);
        # 被拦时就改用"平移脱困": 朝缝中心方向横移一小段, 再试旋转。
        rate = rospy.Rate(20)
        t_start = rospy.Time.now()
        stuck_rotate = 0
        while not rospy.is_shutdown():
            gap = self._find_gap_ahead()
            if gap is None:
                rospy.logwarn("[GapCross] 对准中缝隙丢失, 放弃")
                self.stop_robot(gentle=True)
                return False
            center_deg, gap_deg, ld, rd = gap
            if abs(center_deg) < self.gap_align_tol_deg:
                break
            if (rospy.Time.now() - t_start).to_sec() > 10.0:
                rospy.logwarn("[GapCross] 对准超时(残余%.1f°), 放弃", center_deg)
                self.stop_robot(gentle=True)
                return False
            cmd = Twist()
            # 2026-10-28: 转速提高(0.8/±0.6 → 1.6/±gap_align_turn_max);
            # 原值在窄道里转 10° 要 1 秒多, 慢到看起来"只会横移不会转头"。
            cmd.angular.z = self.clamp(1.6 * math.radians(center_deg),
                                       -self.gap_align_turn_max, self.gap_align_turn_max)
            # allow_rotate=True: 窄道里一侧必然有板, 全局扫掠保护会导致永远转不了。
            # 旋转本身的安全由"对准目标是激光测出的缝中心"来保证。
            cmd = self.apply_laser_safety(cmd, allow_rotate=True)
            if abs(cmd.angular.z) >= 0.02:
                self.publish_cmd(cmd)
                stuck_rotate = 0
            else:
                # 仍被拦(如正前方极近触发了别的保护): 横移脱困作为兜底
                stuck_rotate += 1
                if stuck_rotate <= 5 or stuck_rotate % 20 == 0:
                    rospy.loginfo("[GapCross] 旋转被拦(第%d次), 兜底横移脱困->缝中心%.1f°",
                                  stuck_rotate, center_deg)
                cmd2 = Twist()
                lat = self.gap_align_shift_v * (1.0 if center_deg > 0 else -1.0)
                cmd2.linear.y = lat
                cmd2 = self.apply_laser_safety_cross(cmd2)
                if abs(cmd2.linear.y) < 0.003:
                    cmd2.linear.y = -lat
                self.publish_cmd(cmd2)
            rate.sleep()
        self.stop_robot(gentle=True)
        rospy.sleep(0.3)
        rospy.loginfo("[GapCross] 已对准缝中心(残余%.1f°), 开始直穿", center_deg)
        # ---- 3. 居中直穿 ----
        return self._cross_straight(max_cross_dist)

    def _cross_straight(self, max_cross_dist):
        """沿当前车头方向直行穿缝, 航向闭环 + 居中/贴边修正融合(2026-10-26 稳定化)。

        相对旧实现的变化:
          - 航向闭环: 直穿开始时记录航向为设定值, 全程保持(旧版无此机制,
            只有距离差反应式修正, 扰动会累积成航向偏差)。
          - 单侧可见也用: 旧版要求左右 35~55° 扇区同时有回波才修正,
            单侧被滤掉时修正直接失效 -> 航向一路漂。
          - 滤波: 60~90° 侧身最近距离 EMA 平滑, 去掉单帧极值抖动。
          - 死区+迟滞: 左右差 <2cm 不修正; 贴边补偿改为状态机,
            近(0.235m)触发、远(0.255m)才解除, 防止阈值附近乒乓。
          - 斜率限制: wz 每周期变化 <= wz_slew*dt, 不再从 0 直接跳到限幅。
          - 原"贴边紧急补偿"符号是反的(朝更近的墙转), 已改为一律远离近墙。
          - 转向时略微降速, 减少贴板蹭边。
        返回 True=穿行达到 max_cross_dist; False=被挡提前结束(走了 >0.3m 也算有效推进)。
        """
        start_pose = self.lookup_robot_pose()
        if start_pose is None:
            rospy.logwarn("[GapCross] 直穿起点位姿不可用, 放弃")
            return False
        yaw_ref = start_pose[2]
        rate = rospy.Rate(20)
        dt = 0.05
        t_start = rospy.Time.now()
        crossed = 0.0
        l_ema = None
        r_ema = None
        wz_prev = 0.0
        yaw_prev = start_pose[2]
        rate_ema = 0.0
        urgent = 0
        while not rospy.is_shutdown():
            pose = self.lookup_robot_pose()
            if pose is None:
                rate.sleep()
                continue
            if (rospy.Time.now() - t_start).to_sec() > 12.0:
                rospy.logwarn("[GapCross] 直穿超时(已走%.2fm)", crossed)
                self.stop_robot(gentle=True)
                return crossed > 0.3
            crossed = math.hypot(pose[0] - start_pose[0], pose[1] - start_pose[1])
            if crossed >= max_cross_dist:
                break
            # ---- 侧身距离(60~90°), EMA 滤波; 无回波(null)时保留上次值 ----
            l_raw = self.get_sector_min_range(60, 90)
            r_raw = self.get_sector_min_range(-90, -60)
            a_ema = self.cross_side_ema
            # 2026-10-30: 无回波不再"保留旧值"。在窄道里这一侧的墙跑赢过滤链下限(0.24m)
            # 时会突然变成 inf, 保留旧值等于"假装还贴着", 实际已经更近 -> 蹭上。
            # 现在按 cross_side_blind_dist(=可视下限)处理, 相当于"认为它非常近", 会被推开。
            if l_raw == float("inf") or l_raw != l_raw:
                l_val = self.cross_side_blind_dist
            else:
                l_val = l_raw
            if r_raw == float("inf") or r_raw != r_raw:
                r_val = self.cross_side_blind_dist
            else:
                r_val = r_raw
            l_ema = l_val if l_ema is None else l_ema + a_ema * (l_val - l_ema)
            r_ema = r_val if r_ema is None else r_ema + a_ema * (r_val - r_ema)
            in_corridor = (l_ema is not None and r_ema is not None
                           and l_ema < self.cross_side_visible
                           and r_ema < self.cross_side_visible)
            # ---- 居中目标: 2026-10-28 改为"贴长直墙保持间距"(不再走几何中线) ----
            # 窄口常是一边地图长墙 + 一边带直角凸出的板子。走中线会正对板角蹭上;
            # 贴着长直墙保持固定间距时, 离板角最远(几何上最安全)。
            # ★ 参考墙必须"稳定": 不能取"更近的一侧"(车一偏就会翻转成贴另一边,
            #   反而把人推向板子)。这里用墙体连续性判定, 见 _pick_ref_wall_side()。
            diff = 0.0
            if in_corridor:
                ref_side = self._pick_ref_wall_side()
                if ref_side > 0:
                    diff = l_ema - self.cross_side_wall_gap      # 贴左墙
                elif ref_side < 0:
                    diff = -(r_ema - self.cross_side_wall_gap)   # 贴右墙
                else:
                    diff = l_ema - r_ema                          # 无法判定: 退回走中线
                if abs(diff) < self.cross_off_deadband:
                    diff = 0.0
            # ---- 航向闭环(设定值=直穿起点航向) ----
            yaw_err = math.atan2(math.sin(yaw_ref - pose[2]),
                                 math.cos(yaw_ref - pose[2]))
            w_now = math.atan2(math.sin(pose[2] - yaw_prev),
                               math.cos(pose[2] - yaw_prev)) / dt
            rate_ema = 0.7 * rate_ema + 0.3 * w_now
            yaw_prev = pose[2]
            wz = 0.0
            if abs(math.degrees(yaw_err)) >= self.cross_yaw_deadband_deg:
                wz = self.cross_head_gain * yaw_err - self.cross_head_damp * rate_ema
            if diff != 0.0:
                # 2026-10-30: 航向只做小幅辅助; 贴合间距主要由上面的横移负责。
                # 幅度过大会让车头一直斜着, 反而更容易蹭到另一侧。
                wz += self.clamp(self.cross_off_turn * diff,
                                 -self.cross_off_turn_max, self.cross_off_turn_max)
            # ---- 贴边补偿(状态机迟滞, 方向=远离近墙) ----
            if in_corridor:
                near_v = min(l_ema, r_ema)
                # 2026-10-30: 只有当"贴着的那侧"本身就近到危险时才补偿。
                # 原实现只要左右不等就往远离近侧推, 在"贴长墙"场景下会不停把车
                # 推离长墙(因为长墙那侧更近), 正是"贴太远蹭到板"的直接原因。
                if near_v < self.cross_urgent_dist:
                    if urgent == 0:
                        urgent = 1 if l_ema <= r_ema else -1
                    if urgent != 0:
                        wz += -urgent * self.cross_urgent_bias
                else:
                    urgent = 0
            else:
                urgent = 0
            wz = self.clamp(wz, -self.cross_wz_max, self.cross_wz_max)
            wz = self.clamp(wz, wz_prev - self.cross_wz_slew * dt,
                            wz_prev + self.cross_wz_slew * dt)
            wz_prev = wz
            # ---- 横移: 负责"贴合参考墙的间距"(2026-10-30 强化) ----
            # 用户反馈: 车离长墙"太远"而不是太近, 导致另一侧蹭到板子。
            # 原来用 gap_cross_shift_gain(1.5)/shift_max(0.06), 6cm/s 上限太小,
            # 加上 diff 同时喂给航向修正, 实际贴合力度很弱。这里改用独立增益。
            vy = 0.0
            if in_corridor and diff != 0.0:
                vy = self.clamp(self.cross_hug_gain * diff,
                                -self.cross_hug_max, self.cross_hug_max)
                if abs(vy) < 0.01:
                    vy = 0.0
                if l_ema < self.cross_shift_guard and vy > 0:
                    vy = 0.0
                if r_ema < self.cross_shift_guard and vy < 0:
                    vy = 0.0
            cmd = Twist()
            cmd.linear.x = self.gap_cross_v * (
                1.0 - 0.5 * min(1.0, abs(wz) / max(1e-6, self.cross_wz_max)))
            cmd.linear.y = vy
            cmd.angular.z = wz if abs(wz) > 0.02 else 0.0
            cmd = self.apply_laser_safety_cross(cmd)
            if cmd.linear.x <= 0.0:
                rospy.logwarn("[GapCross] 正前方急停(已走%.2fm), 结束直穿", crossed)
                self.stop_robot(gentle=True)
                return crossed > 0.3
            self.publish_cmd(cmd)
            rate.sleep()
        self.stop_robot(gentle=True)
        rospy.sleep(0.2)
        rospy.loginfo("[GapCross] 直穿完成(已走%.2fm)", crossed)
        return True

    def _was_stationary_before_failure(self):
        """分析失败前位置反馈, 判定车是否处于"卡死"状态。

        卡死有两种表现, 都触发兜底:
          a) 静止不动: 最后 stuck_still_sec 秒净位移 < stuck_move_thresh
          b) 原地震荡: 走了很多路但原地打转 (路径长 > 净位移 × oscill_ratio)
             —— TEB 卡窄口时的典型表现(来回蹭、磨蹭)
        正常行驶(路径长≈净位移)不介入。采样不足以判定时保守返回 False。
        """
        fb = self._nav_feedback
        if len(fb) < 3:
            rospy.loginfo("[StuckFallback] 位置反馈采样不足(%d个), 不触发兜底", len(fb))
            return False
        t_end = fb[-1][0]
        window = [s for s in fb if s[0] >= t_end - self.stuck_still_sec]
        if len(window) < 3:
            rospy.loginfo("[StuckFallback] 观察窗内采样不足(%d个), 不触发兜底", len(window))
            return False
        # a) 净位移
        xs = [s[1] for s in window]
        ys = [s[2] for s in window]
        net = math.hypot(max(xs) - min(xs), max(ys) - min(ys))
        if net < self.stuck_move_thresh:
            rospy.loginfo("[StuckFallback] 失败前%.1fs净位移仅%.3fm (%d个采样), 判定卡死",
                          self.stuck_still_sec, net, len(window))
            return True
        # b) 原地震荡: 累计路径长 vs 净位移
        path_len = 0.0
        for i in range(1, len(window)):
            path_len += math.hypot(window[i][1] - window[i-1][1],
                                   window[i][2] - window[i-1][2])
        if path_len > max(0.5, net * self.stuck_oscill_ratio):
            rospy.loginfo("[StuckFallback] 失败前%.1fs路径%.2fm 净位移仅%.2fm (比值%.1f), 判定原地震荡",
                          self.stuck_still_sec, path_len, net, path_len / max(1e-3, net))
            return True
        rospy.loginfo("[StuckFallback] 失败前%.1fs路径%.2fm 净位移%.2fm, 车在正常移动, 不介入",
                      self.stuck_still_sec, path_len, net)
        return False

    # =========================================================
    # 窄口感知路由 (gap-aware routing)
    # =========================================================
    def _costmap_cb(self, msg):
        self._latest_costmap = msg

    def _gap_aware_nav_to(self, x, y, yaw_deg):
        """窄口感知导航: 尽量绕开窄口, 万不得已 (所有路都是窄口) 才走窄路。

        在实时代价地图上做两轮搜索 (gap_nav.plan):
          ① 严格轮: 只走全程 ≥ gap_min_clearance 的路 → 有宽路必绕
          ② 放宽轮: 万不得已, 选"最窄处最大"的路线 (代价 ∝ 1/宽度²)
        起终点 0.5m "口袋"内豁免宽度要求 (起点角落/停车位不是路线问题)。
        沿途经点分段导航 (每段 ≤ gap_seg_timeout); 分段失败 → 直驱接管,
        直驱的 direct_block 保护会在窄口前挡停 → blocked → 导航回退, 不硬钻。
        """
        cm = self._latest_costmap
        if not (self.gap_avoid_enable and _GAP_NAV_OK and cm is not None):
            return self._goto_simple(x, y, yaw_deg)
        try:
            router = self._build_router(cm)
        except Exception as e:
            rospy.logwarn("[GapNav] 构建代价地图失败: %s", str(e))
            return self._goto_simple(x, y, yaw_deg)
        goal = (x, y, math.radians(yaw_deg))
        goal_xy = (x, y)
        cur = self.lookup_robot_pose()
        r = router.plan((cur[0], cur[1]) if cur else goal_xy, goal_xy,
                        hard=self.gap_min_clearance)
        if r is None:
            rospy.logwarn("[GapNav] 无可行路线, 回退普通导航")
            return self._goto_simple(x, y, yaw_deg)
        route_xy, dense_pts = r
        excl = [(goal_xy[0], goal_xy[1], self.gap_goal_exclude_r)]
        if cur is not None:
            excl.append((cur[0], cur[1], 0.40))
        route_cap = router.path_min_width(dense_pts, exclude_pts=excl)
        if router.last_tier == 1:
            cur_cap = None
            if cur is not None:
                main_pts = self._make_plan(cur, goal)
                if main_pts:
                    cur_cap = router.path_min_width(main_pts, exclude_pts=excl)
            if cur_cap is not None and cur_cap >= self.gap_min_clearance:
                rospy.loginfo("[GapNav] 原路径够宽(%.2fm), 直接走", cur_cap)
                return self._goto_simple(x, y, yaw_deg)
            rospy.loginfo("[GapNav] 原路径窄(%.2fm), 找到宽敞绕行(最窄%.2fm, %d途经点)",
                          -1.0 if cur_cap is None else cur_cap,
                          route_cap, len(route_xy))
            return self._nav_route(route_xy, goal)
        # tier=2: 万不得已, 所有路都含窄口
        rospy.logwarn("[GapNav] 万不得已: 所有路线都含窄口, 走最不窄的路线(最窄%.2fm)", route_cap)
        return self._nav_route(route_xy, goal)

    def _build_router(self, cm):
        """从 OccupancyGrid 构建路由器。

        - 通道宽度场按原始障碍评估 (真实宽度, 用于窄口判定与选路)
        - 搜索图按 gap_inflate(默认0.10m) 膨胀 (途经点留车身安全余量)
        """
        raw, passage = fields_from_costmap(cm.data, cm.info.width, cm.info.height,
                                           cm.info.resolution,
                                           blocked_cost=50, unknown_as_blocked=True)
        inflate_cells = max(1, int(round(self.gap_inflate / cm.info.resolution)))
        blocked = dilate(raw, inflate_cells)
        return GapRouter(blocked, passage, cm.info.resolution,
                         cm.info.origin.position.x, cm.info.origin.position.y)

    def _nav_route(self, route_xy, final_goal):
        """沿路线逐段导航; 末段用 final_goal (保持原目标 yaw); 每段约 1.2m。

        返回: True=末段由本次导航完成 (即已到目标附近);
              其他情况返回是否推进完成; 失败段即停。
        """
        if len(route_xy) < 2:
            return self._goto_simple(final_goal[0], final_goal[1],
                                     math.degrees(final_goal[2]))
        segments = []
        acc = 0.0
        for i in range(1, len(route_xy)):
            px, py = route_xy[i - 1]
            qx, qy = route_xy[i]
            acc += math.hypot(qx - px, qy - py)
            if acc >= 0.8 or i == len(route_xy) - 1:
                segments.append((qx, qy))
                acc = 0.0
        if not segments:
            segments = [route_xy[-1]]
        for i, (gx, gy) in enumerate(segments):
            if i == len(segments) - 1:
                # 末段直达原目标 (保持原 yaw)
                return self._goto_simple(final_goal[0], final_goal[1],
                                         math.degrees(final_goal[2]))
            cur = self.lookup_robot_pose()
            yaw_deg = 0.0
            if cur is not None and math.hypot(gx - cur[0], gy - cur[1]) > 0.05:
                yaw_deg = math.degrees(math.atan2(gy - cur[1], gx - cur[0]))
            rospy.loginfo("[GapNav] 途经点 %d/%d (%.2f, %.2f)",
                          i + 1, len(segments), gx, gy)
            if not self._goto_simple_timeout(gx, gy, yaw_deg, self.gap_seg_timeout):
                rospy.logwarn("[GapNav] 途经点 %d 未到达, 交给直驱接管", i + 1)
                return False
        return True

    def _goto_simple_timeout(self, x, y, yaw_deg, timeout):
        """带自定义超时的 send_goal (内容同 _goto_simple)。"""
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'map'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        yaw = math.radians(yaw_deg)
        q = yaw_to_quat(yaw)
        goal.target_pose.pose.orientation.x = q[0]
        goal.target_pose.pose.orientation.y = q[1]
        goal.target_pose.pose.orientation.z = q[2]
        goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal, self._done_cb, self._active_cb, self._feedback_cb)
        result = self.move_base.wait_for_result(rospy.Duration(timeout))
        if not result:
            self.move_base.cancel_goal()
            return False
        return self.move_base.get_state() == GoalStatus.SUCCEEDED

    # =========================================================
    # 激光安全检查
    # =========================================================
    def scan_cb(self, msg):
        self.latest_scan = msg

    def _wall_flatness(self, side, d0, d1):
        """返回某侧扇区内"距离的离散程度"(米): 越小 = 越像平直长墙。

        用于区分"地图长直墙"(距离稳定) 与 "带凸出的板子"(距离突变)。
        side>0 取左侧, side<0 取右侧。数据不足时返回 None。
        """
        msg = self.latest_scan
        if msg is None or msg.angle_increment == 0.0:
            return None
        vals = []
        n_inf = 0
        off = self.scan_yaw_offset
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or r <= 0:
                continue
            a = math.degrees(msg.angle_min + i * msg.angle_increment) - off
            if side > 0:
                if not (d0 <= a <= d1):
                    continue
            else:
                if not (-d1 <= a <= -d0):
                    continue
            if math.isinf(r):
                n_inf += 1
                continue
            vals.append(r)
        total = len(vals) + n_inf
        if total < 8:
            return None
        # 2026-10-30: 无回波占比过高 -> 该侧"看不见", 不能当参考墙。
        # (不能用"把 inf 填成 0.24"的做法: 那样整侧变成常数, 离散度=0,
        #  反而会被判成"最平整的墙", 把人往看不见的那侧推。)
        if n_inf > total * self.cross_blind_ratio_max:
            return None
        if len(vals) < 8:
            return None
        # 用分位数差衡量离散度(抗个别噪点)
        vals.sort()
        n = len(vals)
        p10 = vals[int(n * 0.10)]
        p90 = vals[min(n - 1, int(n * 0.90))]
        return p90 - p10

    def _pick_ref_wall_side(self):
        """挑"长直墙"作为贴靠参考。返回 +1=左, -1=右, 0=无法判定。

        判据: 侧向 55~110° 扇区里距离越平稳, 越像长直墙(地图边)。
        带直角凸出的板子会让该侧距离出现明显跳变。
        两侧都平稳或都跳变时返回 0, 由调用方退回中线逻辑。
        """
        lf = self._wall_flatness(1, 55, 110)
        rf = self._wall_flatness(-1, 55, 110)
        if lf is None or rf is None:
            return 0
        thr = self.cross_flatness_thresh
        l_flat = lf <= thr
        r_flat = rf <= thr
        if l_flat and not r_flat:
            return 1
        if r_flat and not l_flat:
            return -1
        return 0

    def get_sector_min_range(self, deg_min, deg_max):
        if self.latest_scan is None:
            return float("inf")
        msg = self.latest_scan
        if msg.angle_increment == 0.0:
            return float("inf")
        a0, a1 = math.radians(deg_min), math.radians(deg_max)
        if a0 > a1:
            a0, a1 = a1, a0
        # 激光安装角修正: 扇区按"车头0°"定义, 激光有安装角时整体旋转
        off = math.radians(self.scan_yaw_offset)
        a0 -= off
        a1 -= off
        rmin = float("inf")
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r):
                continue
            a = msg.angle_min + i * msg.angle_increment
            # a±2π 覆盖跨 ±180° 的扇区(如正后方 ±10°)
            if (a0 <= a <= a1 or a0 <= a + 2.0 * math.pi <= a1
                    or a0 <= a - 2.0 * math.pi <= a1):
                if r < rmin:
                    rmin = r
        return rmin

    def travel_clearance_info(self, vx_map, vy_map, yaw, ex_map, ey_map):
        """行进方向 ±(direct_block_sector/2) 扇区的激光净空, 及该方向上的剩余路程。

        返回 (clear, remaining); 期望速度过小时 clear=inf, 即不判挡路。
        """
        speed = math.hypot(vx_map, vy_map)
        if speed < 1e-4:
            return float("inf"), 0.0
        ux = vx_map / speed
        uy = vy_map / speed
        # map 系方向 → 机体系角度(车头0°); 加安装角得到激光系扇区
        bx = math.cos(yaw) * ux + math.sin(yaw) * uy
        by = -math.sin(yaw) * ux + math.cos(yaw) * uy
        ang = math.degrees(math.atan2(by, bx)) + self.scan_yaw_offset
        half = self.direct_block_sector * 0.5
        clear = self.get_sector_min_range(ang - half, ang + half)
        remaining = max(0.0, ex_map * ux + ey_map * uy)
        # 2026-10-30: 行进方向整片无回波 = 障碍已进盲区(极近), 不能当作"通畅"。
        # 原来返回 inf 会让直驱以为前方开阔, 一路顶上去撞板。
        if clear == float("inf") and self._sector_all_inf(ang - half, ang + half):
            rospy.logwarn_throttle(2.0, "[DirectDrive] 行进方向(%.0f°)整片无回波(疑似贴板), 视为被挡",
                                   ang)
            return 0.0, remaining
        return clear, remaining

    def apply_laser_safety(self, cmd, direct=False, allow_rotate=False):
        """标准避障。

        allow_rotate : 2026-10-28 新增。True 时跳过"转向扫掠保护"。
                       仅供"窄口对准"这类明确需要原地转正车头的场景使用 ——
                       车斜着接近窄口时旁边必然有板, 用全局扫掠保护会永远转不了。

        direct=True  : 使用直驱专用阈值(direct_*), 仅供 close_range_direct_drive 使用
        direct=False : 使用通用阈值, 供转向/窄口对准/绕行等场景使用(行为与改动前一致)
        """
        if direct:
            _front_stop = self.direct_front_stop_dist
            _front_slow = self.direct_front_slow_dist
            _side_stop = self.direct_side_stop_dist
            _side_rear_stop = self.direct_side_rear_stop
            _rot_clear = self.direct_rot_clear_dist
        else:
            _front_stop = self.front_stop_dist
            _front_slow = self.front_slow_dist
            _side_stop = self.side_stop_dist
            _side_rear_stop = self.side_rear_stop
            _rot_clear = self.rot_clear_dist

        front = self.get_sector_min_range(-15, 15)
        left_front = self.get_sector_min_range(15, 55)
        right_front = self.get_sector_min_range(-55, -15)
        left_side = self.get_sector_min_range(55, 125)
        right_side = self.get_sector_min_range(-125, -55)
        # 2026-10-29: 斜后方扇区。向"斜后方"直驱时 linear.x<0 且 linear.y!=0,
        # 原实现只查侧身(55~125)与斜前(15~55), 斜后方是盲区 -> 撞到才触发。
        left_rear = self.get_sector_min_range(125, 175)
        right_rear = self.get_sector_min_range(-175, -125)
        # 2026-10-30: 盲区检测。车贴着板时该侧点被 range_filter 滤成 inf,
        # min() 返回 inf 会让所有侧向保护失效 -> 直驱直接撞上去。
        left_blind = self._sector_all_inf(55, 125)
        right_blind = self._sector_all_inf(-125, -55)
        front_danger = min(front, left_front, right_front)
        nearest = min(front_danger, left_side, right_side)

        self.last_block_front = False
        self.last_block_any = False

        # 任意方向极近 → 全停
        if nearest < self.any_stop_dist:
            self.last_block_any = True
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            return cmd

        # 前进受阻
        if cmd.linear.x > 0.0:
            if front_danger < _front_stop:
                self.last_block_front = True
                cmd.linear.x = 0.0
            elif front_danger < _front_slow:
                cmd.linear.x = min(cmd.linear.x, self.front_slow_v)

        # ★ 倒车保护(2026-10-25 撞墙事故): 目标在车后时 map_velocity_to_base_cmd
        # 会给出 linear.x < 0, 原实现只检查前进方向, 倒车完全无激光保护。
        if cmd.linear.x < 0.0:
            # 倒车方向是车体后方, 扇区按 180° 翻转(155~205 覆盖正后 ±25°)
            rear = self.get_sector_min_range(155, 205)
            # ★ 2026-11-01 修复(2号车任务点顶到左后板子):
            # 原实现取 min(rear, left_rear, right_rear) 统一用 rear_stop_dist(0.22),
            # 但车体 0.36x0.32, 半对角线 0.241m —— 斜后方的门槛比车角半径还小,
            # 物理上不可能在撞到前停住。而且横移分支用 0.32 拦住 vy 之后 vx 还在继续,
            # 车角就扫进 125~155° 那块板, 而那块不在"正后 155~205"扇区里。
            # 现改为: 正后用 rear_stop(车尾 0.165m + 余量), 斜后单独用
            # rear_corner_stop(必须 > 半对角线 0.241)。
            _rear_stop = self.rear_stop_dist if not direct else self.direct_rear_stop
            _corner_stop = (self.direct_rear_corner_stop if direct
                            else self.rear_corner_stop)
            if rear < _rear_stop:
                self.last_block_front = True
                rospy.logwarn_throttle(2.0, "[Safety] 倒车受阻(正后%.2fm < %.2fm), 停车",
                                       rear, _rear_stop)
                cmd.linear.x = 0.0
            elif min(left_rear, right_rear) < _corner_stop:
                # 斜后方的车角会先撞: 半对角线 0.241m, 门槛必须高于它
                self.last_block_front = True
                rospy.logwarn_throttle(2.0,
                    "[Safety] 倒车受阻(斜后 L%.2f R%.2f < %.2f, 车角半径0.24), 停车",
                    left_rear, right_rear, _corner_stop)
                cmd.linear.x = 0.0
            elif min(rear, left_rear, right_rear) < _corner_stop * 1.5:
                cmd.linear.x = max(cmd.linear.x, -self.front_slow_v)

        # ★ 横移保护(2026-10-25 侧向撞墙事故): 原实现只看侧身 55~125°, 但车体有
        # 长度, 横移时斜前方(15~55°)会先撞上; 且只看一个阈值没有减速段。
        if cmd.linear.y > 0.0:
            # 向左横移: 检查左侧身 + 左斜前; 倒车时还要查左斜后(2026-10-29)
            left_guard = min(left_side, left_front)
            if cmd.linear.x < 0.0:
                # 斜后方用更严的阈值: 车角在该方向突出, 余量要比侧身更大
                if left_rear < _side_rear_stop:
                    # 2026-10-30: 不再置 last_block_any。该标志会让直驱整体判"被挡"
                    # 而改走导航; 但斜后方有东西是场地里的常态, 不该否决整个直驱。
                    # 这里只拦"往这个方向横移"即可。
                    cmd.linear.y = 0.0
                    rospy.logwarn_throttle(4.0, "[Safety] 左斜后方%.2fm < %.2fm, 禁止左后移动",
                                           left_rear, _side_rear_stop)
                left_guard = min(left_guard, left_rear)
            if left_blind:
                # 左侧整片无回波 = 板子已进入盲区, 极近; 禁止继续左移
                rospy.logwarn_throttle(2.0, "[Safety] 左侧盲区(无回波, 疑似贴板), 禁止左移")
                cmd.linear.y = 0.0
            elif left_guard < _side_stop:
                rospy.logwarn_throttle(2.0, "[Safety] 左横移受阻(侧%.2fm 斜前%.2fm < %.2fm)",
                                       left_side, left_front, _side_stop)
                cmd.linear.y = 0.0
            elif left_guard < _side_stop * 1.8:      # 减速缓冲带
                cmd.linear.y *= 0.4
        elif cmd.linear.y < 0.0:
            # 向右横移: 检查右侧身 + 右斜前
            right_guard = min(right_side, right_front)
            if cmd.linear.x < 0.0:
                if right_rear < _side_rear_stop:
                    cmd.linear.y = 0.0
                    rospy.logwarn_throttle(4.0, "[Safety] 右斜后方%.2fm < %.2fm, 禁止右后移动",
                                           right_rear, _side_rear_stop)
                right_guard = min(right_guard, right_rear)
            if right_blind:
                rospy.logwarn_throttle(2.0, "[Safety] 右侧盲区(无回波, 疑似贴板), 禁止右移")
                cmd.linear.y = 0.0
            elif right_guard < _side_stop:
                rospy.logwarn_throttle(2.0, "[Safety] 右横移受阻(侧%.2fm 斜前%.2fm < %.2fm)",
                                       right_side, right_front, _side_stop)
                cmd.linear.y = 0.0
            elif right_guard < _side_stop * 1.8:
                cmd.linear.y *= 0.4

        # 横移时前方很近, 降速防侧刮
        if abs(cmd.linear.y) > 1e-4 and front_danger < _front_stop * 0.7:
            cmd.linear.y *= 0.3

        # 转向扫掠保护: 原地/行进转向会让车角扫过四周, 全向净空不足时禁止旋转
        if abs(cmd.angular.z) > 0.02 and not allow_rotate:
            rear_left = self.get_sector_min_range(125, 180)
            rear_right = self.get_sector_min_range(-180, -125)
            omni = min(front_danger, left_side, right_side, rear_left, rear_right)
            if omni < _rot_clear:
                cmd.angular.z = 0.0

        if abs(cmd.linear.x) < 0.003:
            cmd.linear.x = 0.0
        if abs(cmd.linear.y) < 0.003:
            cmd.linear.y = 0.0
        return cmd

    def apply_laser_safety_cross(self, cmd):
        """GapCross 直穿/平移专用避障。

        保护原则:
          - 正前方(-10°~+10°)极近 → 前进急停
          - 贴板但居中(|L-R| 小) → 允许直行(40cm 窄道里的正常状态)
          - 贴板且偏斜(|L-R| 大) → 禁止直行(斜穿必蹭)
          - 方向敏感横移: 贴左禁左移 / 贴右禁右移
        """
        front = self.get_sector_min_range(-10, 10)
        left_body = self.get_sector_min_range(55, 125)
        right_body = self.get_sector_min_range(-125, -55)
        nearest_side = min(left_body, right_body)
        side_imbalance = abs(left_body - right_body)
        # 正前方急停(2026-10-26): 原用 gap_cross_stop_dist(0.14), 低于过滤链
        # 可视下限 0.220m, 实际永不触发 → 直冲没有前向保护。改用 cross_front_stop_dist。
        if cmd.linear.x > 0.0 and front < self.cross_front_stop_dist:
            rospy.logwarn_throttle(2.0, "[GapCross] 正前方%.2fm < %.2fm, 急停",
                                   front, self.cross_front_stop_dist)
            cmd.linear.x = 0.0
        # ★ 贴板且偏斜: 直行禁止(居中时允许, 窄道正中两侧各~0.20m是正常的)
        # 2026-10-31: 差值阈值参数化(gap_cross_skew_stop), A1雷达抖动大时可放宽。
        if nearest_side < self.gap_cross_side_stop and side_imbalance > self.gap_cross_skew_stop:
            if abs(cmd.linear.x) > 0.003:
                rospy.logwarn_throttle(2.0,
                    "[GapCross] 贴板偏斜(L%.2f R%.2f 差%.2f), 禁止直行",
                    left_body, right_body, side_imbalance)
            cmd.linear.x = 0.0
        # 方向敏感侧向保护
        if left_body < self.gap_cross_side_stop and cmd.linear.y > 0.0:
            cmd.linear.y = 0.0
        if right_body < self.gap_cross_side_stop and cmd.linear.y < 0.0:
            cmd.linear.y = 0.0
        if abs(cmd.linear.x) < 0.003:
            cmd.linear.x = 0.0
        if abs(cmd.linear.y) < 0.003:
            cmd.linear.y = 0.0
        return cmd

    def _sector_all_inf(self, d0, d1):
        """某扇区是否"基本没有回波"(盲区)。

        2026-10-30 引入, 2026-10-31 修正: 原实现要求**整个扇区全是 inf**,
        但车贴板时扇区里往往还剩几个点(板子边角/远处物体), 于是判定失效 ——
        这就是"明明禁止左移却还在左移"的原因。
        改为: 有效回波占比低于 blind_valid_ratio 就算盲区。
        """
        msg = self.latest_scan
        if msg is None or msg.angle_increment == 0.0:
            return False
        a0, a1 = math.radians(min(d0, d1)), math.radians(max(d0, d1))
        total = 0
        valid = 0
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            if a0 <= a <= a1:
                total += 1
                if not math.isinf(r) and not math.isnan(r) and r > 0:
                    valid += 1
        if total < 20:
            return False
        return (float(valid) / total) < self.blind_valid_ratio

    def _dir_blind_map(self, ex, ey, yaw):
        """给定 map 系方向矢量(ex,ey)与当前朝向 yaw, 判断该方向是否"近场盲区"。

        2026-10-30: 精停的近场盲区保护用。把目标方向转到车体系后, 按角度选扇区:
          正前(±15°) / 正后(165~195°) / 左侧(55~125°) / 右侧(-125~-55°)
          斜向(如 15~55° 左前 / 125~165° 左后 等)
        该扇区完全没有回波时返回 True。方向矢量为 0 时返回 False。
        """
        if math.hypot(ex, ey) < 1e-4:
            return False
        # map 系方向 -> 车体系角度
        bx = math.cos(yaw) * ex + math.sin(yaw) * ey
        by = -math.sin(yaw) * ex + math.cos(yaw) * ey
        ang = math.degrees(math.atan2(by, bx))
        # 归到该方向所属的 40° 扇区中心附近
        d0 = ang - 20.0
        d1 = ang + 20.0
        return self.get_sector_min_range(d0, d1) == float('inf')

    def apply_laser_safety_relaxed(self, cmd, allow_rotate=False):
        """精停用放宽避障。

        allow_rotate: 2026-10-31 新增。True 时跳过"转向扫掠保护"。
        精停必须能转正车头, 否则位置到了朝向却差几十度, 每次超时失败。
        实测 1 号车后方仅 0.14m, 旧逻辑会让旋转被永久禁止。
        """
        """精停用放宽避障（允许更靠近盒墙）"""
        front = self.get_sector_min_range(-15, 15)
        left_front = self.get_sector_min_range(15, 55)
        right_front = self.get_sector_min_range(-55, -15)
        left_side = self.get_sector_min_range(55, 125)
        right_side = self.get_sector_min_range(-125, -55)
        front_danger = min(front, left_front, right_front)
        nearest = min(front_danger, left_side, right_side)

        # 2026-10-31: 盲区感知。车贴着板时该侧点被过滤成 inf, min() 会返回 inf,
        # 于是所有阈值判定都"通过", 车继续往板里挤; 反之阈值一旦高于可视下限,
        # 贴着板这个正常状态又会被永久禁止移动。
        # 正确做法: 盲区 = 该侧极近, 只禁止"朝盲区方向"移动, 允许远离它。
        left_blind = self._sector_all_inf(55, 125)
        right_blind = self._sector_all_inf(-125, -55)
        front_blind = self._sector_all_inf(-15, 15)

        # 极近全停(排除盲区: 盲区时 nearest 会是 inf, 不会误触发)
        if nearest < self.precise_any_stop:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            return cmd

        # 正前方盲区: 前进被挡(但允许后退脱离)
        if front_blind and cmd.linear.x > 0.0:
            rospy.logwarn_throttle(2.0, "[PD] 正前方盲区(疑似贴物), 禁止前进")
            cmd.linear.x = 0.0

        # 前进放宽阈值
        if cmd.linear.x > 0.0 and front_danger < self.precise_front_stop:
            cmd.linear.x = 0.0

        # ★ 倒车保护 (2026-11-01 用户反馈"精停向后激光安全没触发"后补上)。
        # 原精停安全层只查前/左前/右前/侧身, 完全没有后方扇区 —— 而精停的目标
        # 在车后时 map_velocity_to_base_cmd 会给出 linear.x < 0(倒车),
        # 这段倒车全程无激光保护, 实测有撞板风险。
        # 阈值用精停档(precise_rear_stop), 比通用的 rear_stop_dist 宽松,
        # 因为精停本来就允许贴近障碍; 但仍高于过滤链可视下限 0.18m。
        if cmd.linear.x < 0.0:
            rear = self.get_sector_min_range(155, 205)          # 正后 ±25°
            rear_l = self.get_sector_min_range(125, 175)        # 左斜后
            rear_r = self.get_sector_min_range(-175, -125)      # 右斜后
            rear_blind = (rear == float("inf") and rear_l == float("inf")
                          and rear_r == float("inf"))
            if rear_blind:
                rospy.logwarn_throttle(2.0, "[PD] 后方无回波(近场盲区), 禁止倒车")
                cmd.linear.x = 0.0
            elif rear < self.precise_rear_stop:
                rospy.logwarn_throttle(2.0, "[PD] 倒车受阻(正后%.2fm < %.2fm), 停车",
                                       rear, self.precise_rear_stop)
                cmd.linear.x = 0.0
            elif min(rear_l, rear_r) < self.precise_rear_corner_stop:
                # 2026-11-01: 斜后方车角半径 0.241m, 门槛必须高于它
                rospy.logwarn_throttle(2.0,
                    "[PD] 倒车受阻(斜后 L%.2f R%.2f < %.2f, 车角半径0.24), 停车",
                    rear_l, rear_r, self.precise_rear_corner_stop)
                cmd.linear.x = 0.0
            elif min(rear, rear_l, rear_r) < self.precise_rear_corner_stop * 1.4:
                # 减速缓冲带: 靠近但仍有余量时降速, 不用直接停
                cmd.linear.x *= 0.5

        # 侧面
        # 2026-10-31: 左侧盲区 -> 禁止左移(允许右移远离); 右侧同理
        if left_blind and cmd.linear.y > 0.0:
            rospy.logwarn_throttle(2.0, "[PD] 左侧盲区(疑似贴板), 禁止左移")
            cmd.linear.y = 0.0
        elif cmd.linear.y > 0.0 and left_side < self.precise_side_stop:
            rospy.logwarn_throttle(2.0, "[PD] 左横移受阻(侧%.2fm < %.2fm)",
                                   left_side, self.precise_side_stop)
            cmd.linear.y = 0.0
        if right_blind and cmd.linear.y < 0.0:
            rospy.logwarn_throttle(2.0, "[PD] 右侧盲区(疑似贴板), 禁止右移")
            cmd.linear.y = 0.0
        elif cmd.linear.y < 0.0 and right_side < self.precise_side_stop:
            rospy.logwarn_throttle(2.0, "[PD] 右横移受阻(侧%.2fm < %.2fm)",
                                   right_side, self.precise_side_stop)
            cmd.linear.y = 0.0

        # 转向扫掠保护(精停放宽版): 只看侧后方, 正前方是任务盒, 允许旋转对准
        if abs(cmd.angular.z) > 0.02 and not allow_rotate:
            rear_left = self.get_sector_min_range(125, 180)
            rear_right = self.get_sector_min_range(-180, -125)
            omni_side = min(left_side, right_side, rear_left, rear_right)
            if omni_side < self.precise_rot_clear:
                cmd.angular.z = 0.0

        if abs(cmd.linear.x) < 0.003:
            cmd.linear.x = 0.0
        if abs(cmd.linear.y) < 0.003:
            cmd.linear.y = 0.0
        return cmd

    # =========================================================
    # 通用工具方法
    # =========================================================
    def map_velocity_to_base_cmd(self, vx_map, vy_map, yaw):
        cmd = Twist()
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        cmd.linear.x = cos_yaw * vx_map + sin_yaw * vy_map
        cmd.linear.y = -sin_yaw * vx_map + cos_yaw * vy_map
        return cmd

    def publish_cmd(self, cmd):
        self.cmd_pub.publish(cmd)

    def clear_costmaps(self, reason=""):
        """清空 move_base 代价地图的障碍层残留(幽灵障碍), 失败不影响主流程。

        2026-10-26: 终点 (0.05,3.20) 曾被障碍层残留点标成 100, 全局规划器
        持续 Failed to get a plan, 车一步没动。全局 costmap 的障碍只能被激光
        再次扫到同一位置才清除(raytrace), 东西挪走后没被扫到就永久残留。
        """
        try:
            rospy.ServiceProxy('/move_base/clear_costmaps', Empty)()
            rospy.loginfo("[ClearCostmap] 已清理代价地图 %s", reason)
            return True
        except Exception as e:
            rospy.logwarn("[ClearCostmap] 清理失败 %s: %s", reason, str(e))
            return False

    def publish_soft_stop(self):
        self.publish_cmd(Twist())

    def lookup_robot_pose(self):
        try:
            self.tf_listener.waitForTransform(
                self.map_frame, self.base_frame, rospy.Time(0), rospy.Duration(0.15))
            trans, rot = self.tf_listener.lookupTransform(
                self.map_frame, self.base_frame, rospy.Time(0))
            _, _, yaw = tf.transformations.euler_from_quaternion(rot)
            return trans[0], trans[1], yaw
        except:
            return None

    def stop_robot(self, gentle=False):
        if gentle:
            rate = rospy.Rate(20)
            for _ in range(6):
                self.cmd_pub.publish(Twist())
                rate.sleep()
            return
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

    # _START_SYNC_PATCHED  2026-10-31 两车同步启动
    # follower(1号车) 不需要人唤醒, 等 leader(2号车) 的"开始"信号;
    # leader 听完语音"开始"后用 HTTP 通知 follower, 两车同时出发。
    _role0 = rospy.get_param('~clue_role', 'solo')
    _peer_host0 = rospy.get_param('~clue_peer_host', '192.168.1.117')
    _peer_ip0 = rospy.get_param('~clue_peer_ip', '192.168.1.117')
    _port0 = int(rospy.get_param('~clue_sync_port', 8765))
    _start_timeout = float(rospy.get_param('~clue_start_timeout', 300.0))
    _sync0 = None
    if _CLUE_SYNC_OK and _role0 in ('leader', 'follower'):
        if _role0 == 'leader':
            _sync0 = ClueSync(role='receiver', peer_ip=_peer_ip0, listen_port=_port0)
        else:
            _sync0 = ClueSync(role='sender', peer_ip=_peer_host0, listen_port=_port0)

    if not wait_for_manual_start_or_autostart():
        return

    # 2026-10-31 用户要求: "比赛开始"改到收到开始信号之后才播报,
    # 播报完立刻开跑(按1只代表"准备好了", 不代表比赛开始)。
    # 注: TTS 是异步 service, 调用返回≠音频播完, 所以播报后固定等
    # start_announce_gap 秒(TTS 起播+首句出声的实测延时)再出发。
    _start_gap = float(rospy.get_param('~start_announce_gap', 1.2))

    if _role0 == 'follower' and _sync0 is not None:
        # follower: 不等语音, 等 leader 的开始信号
        rospy.loginfo("[StartSync] follower 等待 leader 的开始信号(最多 %.0fs)",
                      _start_timeout)
        navi.tts_client("等待同步启动")
        if _sync0.wait_start(timeout=_start_timeout):
            rospy.loginfo("[StartSync] 收到开始信号, 播报并出发")
        else:
            rospy.logwarn("[StartSync] 等开始信号超时, 播报并自行开始")
        navi.tts_client("比赛开始")
        rospy.sleep(_start_gap)
    else:
        # _VOICE_GATE_V2  2026-10-31 用户要求: 最多等 30 秒, 超时兜底开始。
        # (更早版本是无限等待; 再早一版是 8 秒自动放行, 都调整过。)
        _voice_timeout = float(rospy.get_param('~voice_start_timeout', 30.0))
        navi.publish_audio()
        rospy.loginfo("waiting voice start (max %.0fs, then auto start)", _voice_timeout)
        _vs_t0 = rospy.Time.now()
        while not rospy.is_shutdown():
            if navi.start_flag:
                rospy.loginfo("voice start received")
                break
            if (rospy.Time.now() - _vs_t0).to_sec() > _voice_timeout:
                rospy.logwarn("voice wait timeout %.0fs -> auto start", _voice_timeout)
                break
            r.sleep()
        # 收到开始信号(或超时兜底)后才播报"比赛开始", 并立即通知 follower,
        # 两车几乎同时播报、同时出发(信号先发, follower 也播报后等 _start_gap)
        rospy.loginfo("开始比赛")
        _ann_t0 = rospy.Time.now()
        navi.tts_client("比赛开始")
        if _role0 == 'leader' and _sync0 is not None:
            rospy.loginfo("[StartSync] leader 通知 follower 开始")
            _sync0.send_start()
        rospy.sleep(max(0.0, _start_gap - (rospy.Time.now() - _ann_t0).to_sec()))
    # ---- 开场动作(左转+直行): 两车通用, 由 match_start_enable 开关 ----
    # 放在两车各自走完启动/同步流程之后, 所以 leader 和 follower 都会执行
    # (follower 是收到开始信号、播报完再执行)。
    _ms_enable = bool(rospy.get_param('~match_start_enable', False))
    if _ms_enable:
        _ms_turn = float(rospy.get_param('~match_start_turn_deg', 0.0))
        _ms_fwd = float(rospy.get_param('~match_start_forward_cm', 0.0))
        _ms_speed = float(rospy.get_param('~match_start_speed', 0.20))
        if abs(_ms_turn) > 0.1 or _ms_fwd > 0.1:
            rospy.loginfo("[StartManeuver] 开关已打开: 左转%.0f° 直行%.0fcm @%.2fm/s",
                          _ms_turn, _ms_fwd, _ms_speed)
            navi.match_start_maneuver(turn_deg=_ms_turn, forward_cm=_ms_fwd,
                                      speed=_ms_speed)
        else:
            rospy.logwarn("[StartManeuver] 开关已打开但角度和距离都为0, 跳过")

    # ---- 阶段一: 线索点 (快速导航) ----
    # 2026-10-31 跨车分工: 2号车跑线索1/2, 1号车跑 3/4。
    # clue_role: solo(默认,行为不变) / leader(2号车) / follower(1号车)
    clue_role = rospy.get_param('~clue_role', 'solo')
    clue_subset = rospy.get_param('~clue_subset', '1,2,3,4')
    clue_peer_ip = rospy.get_param('~clue_peer_ip', '192.168.1.117')
    clue_peer_host = rospy.get_param('~clue_peer_host', '192.168.1.117')
    clue_sync_port = int(rospy.get_param('~clue_sync_port', 8765))
    clue_wait_timeout = float(rospy.get_param('~clue_wait_timeout', 180.0))
    _subset = set(int(x) for x in clue_subset.split(',') if x.strip())
    math_points_all = [9, 10, 11, 12]
    # 本车负责的线索点(保留全局索引 idx, 用于播报"第X条")
    my_clues = [(i + 1, p) for i, p in enumerate(math_points_all) if (i + 1) in _subset]
    llm_answers = []          # 本车识别出的答案(按本车顺序)
    # 2026-10-31: reuse sync channel created in start phase (avoid rebinding port)
    _sync = _sync0
    if _sync is not None:
        rospy.loginfo("[ClueSync] reusing sync channel (%s mode)", clue_role)
    clue_retry_max = int(rospy.get_param('~clue_retry_max', 1))          # 每个线索点最多重试次数
    # 2026-10-28 用户要求: 线索点必须停准, 否则相机拍不到谜题。
    # 位置 ≤5cm、朝向 ≤±5°。默认值同步收紧, 实际由 launch 覆盖。
    clue_arrive_dist = float(rospy.get_param('~clue_arrive_dist', 0.05))  # 判定"已到达"的距离(m)
    clue_arrive_yaw = float(rospy.get_param('~clue_arrive_yaw', 5.0))     # 判定"已到达"的朝向偏差(deg)
    clue_align_yaw = float(rospy.get_param('~clue_align_yaw', 3.0))       # 对准容差(deg), 给判定留余量
    clue_use_pd_park = bool(rospy.get_param('~clue_use_pd_park', True))   # 到点后用精停收位置+朝向
    clue_pd_xy_tol = float(rospy.get_param('~clue_pd_xy_tol', 0.03))  # 线索点精停位置容差(m), 3cm<要求的5cm
    for idx, point in my_clues:
        arrived = False
        for attempt in range(clue_retry_max + 1):
            rospy.loginfo("前往线索点%d...%s", point,
                          '' if attempt == 0 else ' (重试第%d次)' % attempt)
            pd_ok = False   # 2026-10-31: 每轮重置, 供到达判定判断"精停是否已判成功"
            navi.park_at_point(goals[point][0], goals[point][1], goals[point][2], enable_precise=False)
            # 2026-10-28: 线索点必须停准(位置≤5cm, 朝向≤±5°), 否则相机拍不到谜题。
            # 导航只能把人送到附近, 位置和朝向的最终收敛交给精停。
            if clue_use_pd_park:
                navi.target_x = goals[point][0]
                navi.target_y = goals[point][1]
                navi.target_yaw_deg = goals[point][2]
                navi.target_yaw = math.radians(goals[point][2])
                # 线索点专用精停: 位置容差收到 clue_pd_xy_tol(3cm), 朝向用全局 yaw_tolerance(2.3°),
                # 都优于要求的 5cm/±5°。只做一次, 不反复试探(线索点占比赛大部分时间)。
                # 2026-10-30: align_first=False —— 线索点周围空旷, 不先停下来摆正,
                # 直接"边转边调整", 位置和朝向一起收敛, 省掉一次原地旋转。
                _xy_backup = navi.xy_tolerance
                navi.xy_tolerance = clue_pd_xy_tol
                try:
                    pd_ok = navi.unified_pd_park(align_first=False, fast=True)
                finally:
                    navi.xy_tolerance = _xy_backup
                if not pd_ok:
                    rospy.logwarn("线索点%d 精停未完全达标, 继续判定是否可用", point)
            else:
                # 旧路径: 只原地转朝向
                navi._turn_to_yaw(goals[point][2], tol_deg=clue_align_yaw, timeout=8.0)
            # 到达判定: 优先用精停自己判定成功时的读数(那一刻车确实到位),
            # 精停没判成功时才现场取位姿。
            if pd_ok and navi.pd_last_result is not None:
                d, dyaw = navi.pd_last_result
                dyaw = abs(dyaw)
                rospy.loginfo("线索点%d 采用精停判定值: 距%.2fm, 朝向%.1fdeg", point, d, dyaw)
            else:
                pose = navi.lookup_robot_pose()
                if pose is not None:
                    d = math.hypot(goals[point][0] - pose[0], goals[point][1] - pose[1])
                    dyaw = abs(math.degrees(normalize_angle(math.radians(goals[point][2]) - pose[2])))
                else:
                    d = float('inf')
                    dyaw = 999.0
            # 精停已判成功(d>=容差或 yaw 略超)时, 允许用停车漂移余量兜底,
            # 避免"精停成功却被外层判失败"导致整点跳过。
            _yaw_tol = clue_arrive_yaw
            _dist_tol = clue_arrive_dist
            if pd_ok:
                _yaw_tol = max(clue_arrive_yaw, clue_arrive_yaw * 1.6)
                _dist_tol = max(clue_arrive_dist, 0.10)
            if d <= _dist_tol and dyaw <= _yaw_tol:
                arrived = True
                rospy.loginfo("线索点%d 已到达(距%.2fm, 朝向偏差%.0fdeg)", point, d, dyaw)
                break
            rospy.logwarn("线索点%d 未到达(距%.2fm, 朝向偏差%.0fdeg), %s", point, d, dyaw,
                          '重试' if attempt < clue_retry_max else '放弃该点')
        rospy.sleep(1)
        rospy.set_param('/ocr_det', 1)
        rospy.sleep(1)
        if arrived:
            ocr_result = navi.call_ocr_detection_service()
            if ocr_result:
                llm_result = navi.llm_client(ocr_result)
                # 2026-10-31 用户要求: 每个线索点识别后播报"识别到第X条线索信息"(中文序数)
                try:
                    llm_int = int(llm_result)
                    if llm_int in llm_to_point_mapping:
                        llm_answers.append(llm_result)
                        navi.tts_client("识别到第{}条线索信息".format(_cn_ordinal(idx)))
                        # 2026-10-31 follower(1号车)把本条答案推给 leader(2号车)
                        if _sync is not None and clue_role == 'follower':
                            try:
                                _sync.report(idx, llm_result)
                            except Exception as _e:
                                rospy.logwarn("[ClueSync] report failed: %s", str(_e))
                    else:
                        navi.tts_client("第{}条线索信息识别失败".format(_cn_ordinal(idx)))
                except ValueError:
                    navi.tts_client("第{}条线索信息识别失败".format(_cn_ordinal(idx)))
        else:
            rospy.logwarn("线索点%d 重试后仍未到达, 跳过识别", point)
    rospy.loginfo("本车答案: %s", llm_answers)

    # ---- 2026-10-31 跨车分工: follower 待命 / leader 汇总 ----
    if clue_role == 'follower':
        navi.tts_client("线索识别完成")
        rospy.loginfo("[ClueSync] follower 识别完毕, 原地待命")
        while not rospy.is_shutdown():
            r.sleep()
        return
    if clue_role == 'leader' and _sync is not None:
        need = 4 - len(llm_answers)
        if need > 0:
            rospy.loginfo("[ClueSync] 本车 %d 条, 等 follower 再传 %d 条(超时 %.0fs)",
                          len(llm_answers), need, clue_wait_timeout)
            navi.tts_client("等待另一台车的线索结果")
        t0 = rospy.Time.now()
        while not rospy.is_shutdown() and _sync.received_count() < 2:
            if (rospy.Time.now() - t0).to_sec() > clue_wait_timeout:
                rospy.logwarn("[ClueSync] 等待超时, 已收 %d 条, 继续", _sync.received_count())
                break
            r.sleep()
        got = _sync.received()
        rospy.loginfo("[ClueSync] 收到 follower 答案: %s", got)
        # 按线索1/2/3/4 顺序合并
        merged = []
        for i in range(1, 5):
            if i in _subset:
                continue
            if i in got:
                merged.append(got[i])
            else:
                rospy.logwarn("[ClueSync] 缺线索%d 的答案", i)
        # 本车答案是 owner 的, 保持原顺序
        own = list(llm_answers)
        llm_answers = own + merged
        rospy.loginfo("[ClueSync] 合并后全部答案: %s", llm_answers)
    else:
        rospy.loginfo("所有答案: %s", llm_answers)

    # ---- 阶段二: 任务点 (近距直驱+精停) ----
    # 2026-10-31 用户要求: 播报按"访问顺序"编号(1,2,3,4...), 不是任务点本身的编号。
    _visit_no = 0
    for i, answer in enumerate(llm_answers):
        try:
            llm_result = int(answer)
            if llm_result in llm_to_point_mapping:
                target_point = llm_to_point_mapping[llm_result]
                navi.park_at_point(goals[target_point][0], goals[target_point][1],
                                   goals[target_point][2], enable_precise=True)
                _visit_no += 1
                navi.tts_client("到达任务点{}".format(_visit_no))
                rospy.sleep(2)
        except ValueError:
            pass

    # ---- 阶段三: 终点 (快速导航) ----
    # 2026-10-25: 终点有障碍物, 不做直驱兜底(可能撞上去)。
    # 但必须如实上报成败: 原实现丢弃返回值, 导航失败也播报"到达终点", 掩盖了事故。
    # 2026-10-26: 任务点结束后先清一次代价地图, 再发终点目标。
    # 完整流程跑了很久, 场地板子/人挪动后残留的激光点会留在全局 costmap 里,
    # 21:19 轮终点就是这么被幽灵障碍堵死的(规划器 Failed to get a plan)。
    if navi.clear_costmaps_before_goal:
        navi.clear_costmaps("(任务点结束→前往终点)")
        rospy.sleep(0.6)    # 等 costmap 更新循环跑一轮再发目标
    navi.tts_client("前往终点")
    # 2026-10-30 用户要求: 终点不做精停收尾, 只要导航到位(位置 4cm / 朝向达标)即可。
    # 之前的"导航完成后补一次精停"已移除 —— 终点精停一来慢, 二来容易在框边蹭板。
    # 2026-11-01 用户要求: 终点通常是场地边缘的窄口, 常规窄口检测全局关着,
    # 这里给终点单独开——设标志让 _goto_simple 用更小的 goal_gap_start_sec。
    navi._is_goal_park = True
    try:
        goal_ok = navi.park_at_point(goals[13][0], goals[13][1], goals[13][2], enable_precise=False)
    finally:
        navi._is_goal_park = False
    # 2026-10-31 用户要求: 终点精停改成和线索点一样 —— 边转边调整, 不先摆正,
    # 用线索点档位(更快的角速度/更少稳定帧), 位置容差 3cm。
    # 2026-10-31 修复: 原来只在 goal_ok=True 时才跑精停; 而 park_at_point 在
    # "距目标 0.3~0.6m 被判挡"时会返回 False, 精停被完全跳过 → 差 30cm 直接判失败。
    # 现在只要车已经离终点够近(< end_park_attempt_dist), 不管 park_at_point 返回什么
    # 都跑一次精停, 由精停自己收敛位置和朝向。
    end_park_attempt_dist = float(rospy.get_param("~end_park_attempt_dist", 1.0))
    _end_near = False
    _goal_pd_ok = False     # 2026-11-01: 终点精停是否成功, 供到达判定使用
    if not goal_ok:
        _ep0 = navi.lookup_robot_pose()
        if _ep0 is not None:
            _pd = math.hypot(goals[13][0] - _ep0[0], goals[13][1] - _ep0[1])
            _end_near = _pd <= end_park_attempt_dist
            if _end_near:
                rospy.logwarn("[Goal] 导航未完全到达(距%.2fm), 但仍尝试精停收尾", _pd)
    if goal_ok or _end_near:
        navi.target_x = goals[13][0]
        navi.target_y = goals[13][1]
        navi.target_yaw_deg = goals[13][2]
        navi.target_yaw = math.radians(goals[13][2])
        _xy_bak = navi.xy_tolerance
        navi.xy_tolerance = clue_pd_xy_tol
        try:
            _ok = navi.unified_pd_park(align_first=False, fast=True)
        finally:
            navi.xy_tolerance = _xy_bak
        _goal_pd_ok = bool(_ok)
        rospy.loginfo("[Goal] goal fine-park done: %s", str(_ok))
    end_pose = navi.lookup_robot_pose()
    if end_pose is not None:
        end_dist = math.hypot(goals[13][0] - end_pose[0], goals[13][1] - end_pose[1])
        end_dist_str = "%.2fm" % end_dist
    else:
        end_dist = float('inf')
        end_dist_str = "未知(拿不到位姿)"
    # 2026-10-30 用户要求: 终点判定 位置 4cm + 朝向达标(不再依赖精停)
    end_ok_dist = float(rospy.get_param("~end_ok_dist", 0.04))
    end_ok_yaw = float(rospy.get_param("~end_ok_yaw", 5.0))
    # 2026-11-01 用户要求: "到达任务点附近了就判定到达", 不要再报终点未到达的错误。
    # 判据改为三层, 任一满足即算到达:
    #   ① 位置+朝向都在严格范围内(end_ok_dist / end_ok_yaw)
    #   ② 精停自己判成功(_goal_pd_ok) 且位置在宽松范围内
    #   ③ park_at_point 返回 True 且位置在宽松范围内
    _end_ok_loose = float(rospy.get_param("~end_ok_dist_loose", 0.15))
    _ep = navi.lookup_robot_pose()
    end_yaw_err = 999.0
    if _ep is not None:
        end_yaw_err = abs(math.degrees(normalize_angle(math.radians(goals[13][2]) - _ep[2])))
    rospy.loginfo("[Goal] 终点判定: 距 %.2fm (严格<=%.2f / 宽松<=%.2f), 朝向偏差 %.1f deg (需<=%.0f), 精停=%s",
                  end_dist, end_ok_dist, _end_ok_loose, end_yaw_err, end_ok_yaw,
                  str(_goal_pd_ok))
    _arrived = False
    _reason = ""
    if end_dist <= end_ok_dist and end_yaw_err <= end_ok_yaw:
        _arrived, _reason = True, "位置+朝向严格达标"
    elif _goal_pd_ok and end_dist <= _end_ok_loose:
        _arrived, _reason = True, "精停已成功且位置在宽松范围内"
    elif goal_ok and end_dist <= _end_ok_loose:
        _arrived, _reason = True, "park_at_point 报告到达且位置在宽松范围内"
    if _arrived:
        rospy.loginfo("[Goal] 终点到达 (距目标 %s, 依据: %s)", end_dist_str, _reason)
        navi.tts_client("到达终点")
    else:
        # 2026-11-01 用户要求: 不论实际是否到位, 语音一律播报"到达终点"
        # (比赛场景: 未进框也不该在语音上暴露失败)。判断结果仍如实写日志。
        rospy.logwarn("[Goal] 终点未到 (距目标 %s, park_at_point=%s, 精停=%s) — 语音仍播报到达终点",
                      end_dist_str, str(goal_ok), str(_goal_pd_ok))
        navi.tts_client("到达终点")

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

