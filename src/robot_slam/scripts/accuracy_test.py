#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# ============================================================================
# accuracy_test.py — 跑点精度测试（2026-09-23）
# 行为：脚本启动后，自动依次导航到 goalList 中的每个点（复用 main.py 的
#       导航+直驱+精停流水线），每到一个点打印误差报告，全部跑完后自动退出。
# 用途：验证导航+直驱+精停的实际停靠精度（xy 误差、朝向误差）。
# 参数：与比赛 multi_goal.launch 完全一致（本文件不定义参数，全部由 launch 传入）。
# ============================================================================

import math
import rospy
import sys
import traceback
from math import pi

# 从 main.py 导入（同一目录），复用其全部逻辑与参数
import main as main_mod


class accuracy_tester(main_mod.navigation_demo):
    def __init__(self):
        main_mod.navigation_demo.__init__(self)
        self.results = []   # (idx, dist, yaw_err_deg)

    def report_accuracy(self, idx, gx, gy, gyaw_deg):
        """读取当前位姿并打印与目标点的误差报告"""
        pose = self.lookup_robot_pose()
        if pose is None:
            rospy.logwarn("[Test] 点%d 无法读取位姿, 跳过误差报告", idx)
            return
        rx, ry, ryaw = pose
        dx = rx - gx
        dy = ry - gy
        dist = math.hypot(dx, dy)
        yaw_err = main_mod.normalize_angle(ryaw - math.radians(gyaw_deg))
        self.results.append((idx, dist, math.degrees(yaw_err)))
        rospy.loginfo("=" * 56)
        rospy.loginfo("[Test] 点%d 完成: 目标(%.3f, %.3f, %.1fdeg)", idx, gx, gy, gyaw_deg)
        rospy.loginfo("[Test]   实际(%.3f, %.3f, %.1fdeg)", rx, ry, math.degrees(ryaw))
        rospy.loginfo("[Test]   xy误差: %.3f m  (dx=%.3f, dy=%.3f)", dist, dx, dy)
        rospy.loginfo("[Test]   yaw误差: %.2f deg", math.degrees(yaw_err))
        rospy.loginfo("=" * 56)

    def print_summary(self):
        rospy.loginfo("#" * 56)
        rospy.loginfo("# 跑点精度汇总 (xy 误差 / yaw 误差):")
        if self.results:
            dists = [r[1] for r in self.results]
            yaws = [abs(r[2]) for r in self.results]
            for idx, d, ye in self.results:
                rospy.loginfo("#   点%d:  %.3f m / %.2f deg", idx, d, ye)
            rospy.loginfo("#  最大: %.3f m / %.2f deg", max(dists), max(yaws))
            rospy.loginfo("#  平均: %.3f m / %.2f deg",
                          sum(dists) / len(dists), sum(yaws) / len(yaws))
        rospy.loginfo("#" * 56)


def main():
    rospy.init_node('accuracy_test', anonymous=True)

    goalListX = rospy.get_param('~goalListX', '1.0, 1.0')
    goalListY = rospy.get_param('~goalListY', '1.0, 2.0')
    goalListYaw = rospy.get_param('~goalListYaw', '0, 90')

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
    navi = accuracy_tester()
    navi._wait_imu_ready(timeout=30.0, stable_time=3.0)
    navi.set_pose()
    rospy.loginfo("[Test] 等待 AMCL 收敛 (8 秒)...")
    rospy.sleep(8.0)

    # 跑点精度测试不需要人工确认，直接开始
    rospy.loginfo("=" * 56)
    rospy.loginfo("[Test] 跑点精度测试开始, 共 %d 个点", len(goals))
    for i, g in enumerate(goals):
        rospy.loginfo("[Test] 目标%d: (%.3f, %.3f, %.1fdeg)", i + 1, g[0], g[1], g[2])

    for idx, g in enumerate(goals, start=1):
        rospy.loginfo("[Test] >>> 前往点%d: (%.3f, %.3f, %.1fdeg)", idx, g[0], g[1], g[2])
        try:
            navi.park_at_point(g[0], g[1], g[2], enable_precise=True)
        except Exception as e:
            rospy.logerr("[Test] 点%d 异常: %s", idx, str(e))
            rospy.logerr(traceback.format_exc())
        navi.report_accuracy(idx, g[0], g[1], g[2])
        rospy.sleep(1.0)

    rospy.loginfo("=" * 56)
    rospy.loginfo("[Test] 全部 %d 个点跑完, 测试结束", len(goals))
    navi.print_summary()
    rospy.loginfo("=" * 56)


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except KeyboardInterrupt:
        pass
    except Exception as e:
        try:
            rospy.logerr("accuracy_test 主线程异常退出: %s", str(e))
            rospy.logerr(traceback.format_exc())
        except Exception:
            sys.stderr.write("accuracy_test 主线程异常退出: %s\n" % str(e))
            traceback.print_exc()
        raise
