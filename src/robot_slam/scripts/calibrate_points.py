#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""任务点位标定工具 (2026-10-30)

用法:
  1. 正常启动导航 (roscore + abot_bringup + navigation.launch), 让 AMCL 收敛
  2. 用手柄/遥控把车开到目标任务点上, 停稳
  3. 运行本脚本:  python2 ~/xh_zhou_ws/src/robot_slam/scripts/calibrate_points.py
  4. 按提示输入点位编号(1~9 对应九宫格任务点), 回车即记录当前位姿
  5. 全部记录完输入 q, 脚本打印可直接粘贴进 multi_goal.launch 的三组数组

说明:
  - 位置取自 /amcl_pose (map 坐标系), 与导航用的是同一坐标系
  - 同时显示协方差: 数值偏大说明定位还没收敛, 建议等几秒再记录
  - 记录结果会自动存一份到 ~/xh_zhou_ws/src/robot_slam/scripts/points_calib_<时间>.txt
"""
import math
import os
import sys
import rospy

# Python2 在非 UTF-8 locale 下 print 中文会抛 UnicodeEncodeError
reload(sys)
sys.setdefaultencoding('utf-8')
import time
import threading
from geometry_msgs.msg import PoseWithCovarianceStamped
import tf.transformations as tft

# 九宫格索引 -> 物理位置说明 (与当前 launch 的 goalListX/Y 顺序对应)
INDEX_DESC = {
    1: u"任务点索引0  左列-下",
    2: u"任务点索引1  左列-中",
    3: u"任务点索引2  左列-上",
    4: u"任务点索引3  中列-下",
    5: u"任务点索引4  中列-中",
    6: u"任务点索引5  中列-上",
    7: u"任务点索引6  右列-下",
    8: u"任务点索引7  右列-中",
    9: u"任务点索引8  右列-上",
    10: u"线索点9   (索引9)",
    11: u"线索点10  (索引10)",
    12: u"线索点11  (索引11)",
    13: u"线索点12  (索引12)",
    14: u"终点      (索引13)",
}

latest = {'pose': None, 'cov': 0.0, 't': 0.0}
lock = threading.Lock()


def _cb(msg):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    _, _, yaw = tft.euler_from_quaternion([q.x, q.y, q.z, q.w])
    cov = msg.pose.covariance
    with lock:
        latest['pose'] = (p.x, p.y, math.degrees(yaw))
        latest['cov'] = max(cov[0], cov[7], cov[35])
        latest['t'] = time.time()


def cur_pose():
    with lock:
        if latest['pose'] is None:
            return None, 0.0, 0.0
        return latest['pose'], latest['cov'], time.time() - latest['t']


def main():
    rospy.init_node('points_calibrate', anonymous=True)
    rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, _cb, queue_size=1)

    print(u"\n等待 /amcl_pose ...")
    t0 = time.time()
    while not rospy.is_shutdown():
        p, cov, age = cur_pose()
        if p is not None:
            break
        if time.time() - t0 > 30:
            print(u"30 秒内没收到 /amcl_pose —— 请确认导航/AMCL 已启动")
            return
        time.sleep(0.2)
    print(u"已收到位姿。\n")

    print(u"=" * 62)
    print(u"  任务点位标定")
    print(u"=" * 62)
    print(u"  把车开到点位并停稳, 然后输入编号 + 回车 记录")
    print(u"  编号: 1~9 = 九宫格任务点(索引0~8)")
    print(u"        10~13 = 线索点9~12,  14 = 终点")
    print(u"  其他命令:  p=查看当前位姿   l=列出已记录   u=撤销上一条")
    print(u"             s=保存并输出   q=结束")
    print(u"=" * 62)

    pts = {}   # index(0~13) -> (x, y, yaw_deg)
    order = []

    while not rospy.is_shutdown():
        try:
            sys.stdout.write("\nindex/cmd> ")
            sys.stdout.flush()
            raw = raw_input().strip()
        except EOFError:
            break
        if not raw:
            continue
        low = raw.lower()

        if low == 'q':
            break
        if low == 'p':
            p, cov, age = cur_pose()
            if p is None:
                print(u"  暂无位姿")
            else:
                print(u"  当前 x=%.3f  y=%.3f  yaw=%.1f°   协方差=%.5f  延迟=%.1fs"
                      % (p[0], p[1], p[2], cov, age))
                if cov > 0.01 or age > 2.0:
                    print(u"  ⚠ 定位可能未收敛或数据偏旧, 建议等几秒再记录")
            continue
        if low == 'l':
            if not order:
                print(u"  还没有记录任何点")
            for idx in order:
                x, y, yaw = pts[idx]
                print(u"  [%2d] %-22s x=%.3f  y=%.3f  yaw=%+.1f°"
                      % (idx + 1, INDEX_DESC.get(idx + 1, u''), x, y, yaw))
            continue
        if low == 'u':
            if order:
                idx = order.pop()
                pts.pop(idx, None)
                print(u"  已撤销: [%d] %s" % (idx + 1, INDEX_DESC.get(idx + 1, u'')))
            else:
                print(u"  没有可撤销的记录")
            continue
        if low == 's':
            break

        # 数字: 记录
        try:
            no = int(raw)
        except ValueError:
            print(u"  无法识别: %s" % raw)
            continue
        if no < 1 or no > 14:
            print(u"  编号范围 1~14")
            continue
        idx = no - 1

        p, cov, age = cur_pose()
        if p is None:
            print(u"  暂无位姿, 稍后再试")
            continue
        if age > 2.0:
            print(u"  ⚠ 位姿已 %.1fs 未更新, 确认导航是否还在运行" % age)
        if cov > 0.01:
            print(u"  ⚠ 协方差 %.5f 偏大, 定位可能没收敛(建议多等几秒)" % cov)

        if idx in pts:
            old = pts[idx]
            print(u"  [%d] 原记录 x=%.3f y=%.3f yaw=%+.1f° 将被覆盖"
                  % (no, old[0], old[1], old[2]))
        pts[idx] = (p[0], p[1], p[2])
        if idx not in order:
            order.append(idx)
        order.sort()
        print(u"  ✓ [%d] %-22s x=%.3f  y=%.3f  yaw=%+.1f°"
              % (no, INDEX_DESC.get(no, u''), p[0], p[1], p[2]))

    if not pts:
        print(u"\n没有任何记录, 退出。")
        return

    # ---- 输出 ----
    xs, ys, yaws = [], [], []
    for i in range(14):
        if i in pts:
            x, y, yaw = pts[i]
            xs.append('%.2f' % x)
            ys.append('%.2f' % y)
            yaws.append('%d' % int(round(yaw)))
        else:
            xs.append('0.00')
            ys.append('0.00')
            yaws.append('0')

    out = []
    out.append(u"<!-- 点位标定结果  生成于 %s -->" % time.strftime('%Y-%m-%d %H:%M:%S'))
    missing = [i + 1 for i in range(14) if i not in pts]
    if missing:
        out.append(u"<!-- ⚠ 未记录的点位(用 0.00 占位): %s -->"
                   % u', '.join(str(m) for m in missing))
    out.append(u'    <param name="goalListX" value="%s" />' % u', '.join(xs))
    out.append(u'    <param name="goalListY" value="%s" />' % u', '.join(ys))
    out.append(u'    <param name="goalListYaw" value="%s" />' % u', '.join(yaws))

    text = u'\n'.join(out)

    print(u"\n" + u"=" * 62)
    print(u"  标定结果 (复制下面三行替换 multi_goal.launch 里对应的三行)")
    print(u"=" * 62)
    for ln in out:
        print(ln)
    print(u"=" * 62)

    # 相邻任务点间距自检(帮助发现漏记/记错)
    if len(pts) >= 2:
        print(u"\n相邻点位间距自检:")
        prev = None
        for idx in order:
            x, y, _ = pts[idx]
            if prev is not None:
                d = math.hypot(x - pts[prev][0], y - pts[prev][1])
                flag = u'  ⚠ 偏大' if d > 1.0 else (u'  ⚠ 偏小' if d < 0.15 else u'')
                print(u"  [%2d]→[%2d]  %.3f m%s" % (prev + 1, idx + 1, d, flag))
            prev = idx

    try:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            'points_calib_%s.txt' % time.strftime('%Y%m%d_%H%M%S'))
        with open(path, 'w') as f:
            f.write(text.encode('utf-8') + '\n')
        print(u"\n已保存: %s" % path)
    except Exception as e:
        print(u"\n保存失败(不影响上面的输出): %s" % e)


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass