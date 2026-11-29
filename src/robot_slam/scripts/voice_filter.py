#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import rospy
from std_msgs.msg import String

class VoiceFilter:
    WAKE_WORDS = ['开始比赛', '开始', '启动', '出发']
    
    def __init__(self):
        rospy.init_node('voice_filter', anonymous=False)
        
        self.voice_sub = rospy.Subscriber('/voiceWords', String, self.voice_callback, queue_size=10)
        self.filtered_pub = rospy.Publisher('/voice_filtered', String, queue_size=10)
        
        rospy.loginfo("===== 语音过滤节点启动 =====")
        rospy.loginfo("唤醒词: %s", ' / '.join(self.WAKE_WORDS))
    
    def voice_callback(self, msg):
        text = msg.data.strip()
        if not text:
            return
        
        rospy.loginfo("收到原始语音: %s", text)
        
        for wake_word in self.WAKE_WORDS:
            if wake_word in text:
                rospy.loginfo("检测到唤醒词: %s -> 发送过滤消息", wake_word)
                self.filtered_pub.publish(String("开始"))
                return
        
        rospy.loginfo("未检测到唤醒词，忽略: %s", text)

if __name__ == "__main__":
    try:
        VoiceFilter()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("语音过滤节点退出")
