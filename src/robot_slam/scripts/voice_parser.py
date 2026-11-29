#!/usr/bin/env python2
# -*- coding: utf-8 -*-
# Python2 + UTF-8 中文编码
# 功能：语音文本解析 -> 提取靶标ID -> 发布对应话题
import rospy
from std_msgs.msg import String, Int32

class VoiceParser:
    # ===================== 可配置常量（集中管理，方便调试） =====================
    # 靶标数字范围
    ROTATING_TARGET_RANGE = (1, 5)   # 旋转靶：1-5
    MOVING_TARGET_RANGE = (6, 8)     # 移动靶：6-8
    # 自动关闭时间（秒）
    AUTO_SHUTDOWN_SECONDS = 60
    # 话题名称
    VOICE_SUB_TOPIC = 'voiceWords'
    ROTATING_PUB_TOPIC = 'target_id_rotating'
    MOVING_PUB_TOPIC = 'target_id_moving'

    def __init__(self):
        # 初始化ROS节点
        rospy.init_node('voice_parser', anonymous=False)
        
        # 状态变量
        self.rotating_id = None
        self.moving_id = None
        self.is_parsed = False  # 识别完成锁定标志，防止重复处理

        # 订阅/发布
        rospy.Subscriber(self.VOICE_SUB_TOPIC, String, self.text_callback, queue_size=10)
        self.rotating_pub = rospy.Publisher(self.ROTATING_PUB_TOPIC, Int32, queue_size=5)
        self.moving_pub = rospy.Publisher(self.MOVING_PUB_TOPIC, Int32, queue_size=5)
        
        # 自动关闭定时器
        self.timer = rospy.Timer(rospy.Duration(self.AUTO_SHUTDOWN_SECONDS), self.shutdown_node, oneshot=True)
        rospy.loginfo("===== 语音解析节点启动 =====")
        rospy.loginfo("超时关闭时间：%d秒", self.AUTO_SHUTDOWN_SECONDS)
        rospy.loginfo("识别规则：旋转靶(1-5) | 移动靶(6-8)，数字顺序不限")

    def shutdown_node(self, event):
        """定时自动关闭节点"""
        rospy.loginfo("\n===== 计时结束，节点自动关闭 =====")
        # 打印最终识别结果
        rospy.loginfo("最终识别 -> 旋转靶ID：%s | 移动靶ID：%s", 
                      str(self.rotating_id) if self.rotating_id else "未识别",
                      str(self.moving_id) if self.moving_id else "未识别")
        rospy.signal_shutdown("语音解析超时自动关闭")

    def text_callback(self, msg):
        """语音文本回调：核心解析逻辑"""
        # 已完成识别，直接忽略后续消息（防止语音重复推送干扰）
        if self.is_parsed:
            return
            
        text = msg.data.strip()
        # 过滤空文本
        if not text:
            rospy.logwarn("收到空语音文本，忽略")
            return

        rospy.loginfo("收到语音内容：%s", text)
        
        # 提取所有数字（兼容连续数字、混合字符）
        numbers = []
        for char in text:
            if char.isdigit():
                try:
                    numbers.append(int(char))
                except ValueError:
                    continue
        
        if not numbers:
            rospy.logwarn("未检测到任何有效数字")
            return

        # 解析靶标ID（只取第一个有效数字）
        self._parse_target_ids(numbers)
        # 发布结果
        self._publish_results()
        # 锁定状态：识别完成后不再处理新消息
        self.is_parsed = True
        rospy.loginfo("===== 识别完成，已锁定结果 =====")

    def _parse_target_ids(self, numbers):
        """内部方法：解析旋转靶/移动靶ID"""
        for num in numbers:
            # 赋值旋转靶ID（仅赋值一次）
            if self.ROTATING_TARGET_RANGE[0] <= num <= self.ROTATING_TARGET_RANGE[1] and self.rotating_id is None:
                self.rotating_id = num
            # 赋值移动靶ID（仅赋值一次）
            elif self.MOVING_TARGET_RANGE[0] <= num <= self.MOVING_TARGET_RANGE[1] and self.moving_id is None:
                self.moving_id = num

    def _publish_results(self):
        """内部方法：发布识别结果"""
        # 发布旋转靶ID
        if self.rotating_id is not None:
            self.rotating_pub.publish(self.rotating_id)
            rospy.loginfo("✅ 已发布旋转靶ID：%d", self.rotating_id)
        else:
            rospy.logwarn("⚠️ 未识别到旋转靶ID（1-5）")

        # 发布移动靶ID
        if self.moving_id is not None:
            self.moving_pub.publish(self.moving_id)
            rospy.loginfo("✅ 已发布移动靶ID：%d", self.moving_id)
        else:
            rospy.logwarn("⚠️ 未识别到移动靶ID（6-8）")

# 主程序
if __name__ == "__main__":
    try:
        parser = VoiceParser()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("语音解析节点手动退出")