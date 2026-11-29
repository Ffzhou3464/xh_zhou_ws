#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""
tf_republish.py — map→odom 时间戳保鲜节点

问题背景：
  AMCL 只在机器人移动超过 update_min_d/update_min_a 时才更新滤波并发布 map→odom。
  小车停在取数点做 OCR/LLM 期间（十几秒）不移动 → map→odom 时间戳过期 →
  costmap / move_base 用 now() 查位姿时抛 ExtrapolationException →
  代价地图抱着旧位姿不动（Rviz 巨大错位）、规划失败、车原地停 5 秒。

本节点做什么：
  监听 /tf，缓存最新一次 AMCL 发布的 map→odom 变换；
  以固定频率（默认 30Hz）用"当前时间 + 小量前瞻"重新广播同一个变换。
  变换的**数值完全不变**，只刷新时间戳，因此不影响定位精度，
  只是让下游（costmap/move_base/TEB）永远能查到新鲜的 TF。

为什么还要"前瞻"（~future，默认 0.1s）：
  tf2 的 lookupTransform(..., now) 要求缓冲区里存在**跨过 now 两侧**的样本，
  只在过去的样本会抛 ExtrapolationException。AMCL 自己的做法就是靠
  transform_tolerance 把时间戳打到未来。本节点同理，把时间戳打到 now+~future，
  这样即使 AMCL 完全静默，下游按 now 查询也永远有可插值的样本。

不做的事：不修改 AMCL 参数、不改变 map→odom 的数值、不发布其他任何变换。
"""
import rospy
import tf2_ros
from tf2_msgs.msg import TFMessage

latest = {}
counts = {'in': 0, 'out': 0}
CFG = {}


def tf_cb(msg):
    for tr in msg.transforms:
        if tr.header.frame_id == CFG['map'] and tr.child_frame_id == CFG['odom']:
            latest['tf'] = tr
            counts['in'] += 1


def main():
    rospy.init_node('tf_republish', anonymous=False)
    CFG['map'] = rospy.get_param('~map_frame', 'map')
    CFG['odom'] = rospy.get_param('~odom_frame', 'odom')
    rate_hz = rospy.get_param('~rate', 30.0)
    future = rospy.get_param('~future', 0.1)

    rospy.Subscriber('/tf', TFMessage, tf_cb, queue_size=50)
    br = tf2_ros.TransformBroadcaster()
    rate = rospy.Rate(rate_hz)
    rospy.loginfo("[tf_republish] 启动：%.0f Hz 刷新 %s->%s 时间戳（前瞻 %.2fs），等待首个变换...",
                  rate_hz, CFG['map'], CFG['odom'], future)
    last_log = rospy.Time.now()
    while not rospy.is_shutdown():
        tr = latest.get('tf')
        if tr is not None:
            tr.header.stamp = rospy.Time.now() + rospy.Duration(future)
            br.sendTransform(tr)
            counts['out'] += 1
        rate.sleep()
        if (rospy.Time.now() - last_log).to_sec() >= 30.0:
            last_log = rospy.Time.now()
            rospy.loginfo("[tf_republish] 收到 AMCL 变换 %d 次 / 重发 %d 次",
                          counts['in'], counts['out'])


if __name__ == '__main__':
    main()
