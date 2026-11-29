#!/home/abot/anaconda3/bin/python3
# -*- coding: utf-8 -*-
'''
Copyright (c) [Zachary]
本代码受版权法保护，未经授权禁止任何形式的复制、分发、修改等使用行为。
Author:Zachary
'''
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image as ROSImage
from std_srvs.srv import Trigger, TriggerResponse
import sys
import threading

from rapidocr_onnxruntime import RapidOCR

class OCRNode:
    def __init__(self):
        self.sub = rospy.Subscriber('/usb_cam/image_raw', ROSImage, self.top_view_shot)
        self.img_bgr = None
        self.img_lock = threading.Lock()
        self.image_ready = threading.Event()
        rospy.loginfo("OCR初始化完成（内存直传模式）")

    def imgmsg_to_cv2(self, img_msg):
        dtype = np.dtype("uint8")
        dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')
        image_opencv = np.ndarray(
            shape=(img_msg.height, img_msg.width, 3), 
            dtype=dtype, 
            buffer=img_msg.data
        )

        if img_msg.is_bigendian == (sys.byteorder == 'little'):
            image_opencv = image_opencv.byteswap().newbyteorder()

        if img_msg.encoding == "rgb8":
            image_opencv = cv2.cvtColor(image_opencv, cv2.COLOR_RGB2BGR)
        elif img_msg.encoding == "mono8":
            image_opencv = cv2.cvtColor(image_opencv, cv2.COLOR_GRAY2BGR)
        return image_opencv

    def top_view_shot(self, image_msg):
        ocr_det = rospy.get_param('/ocr_det', 255)
        
        if ocr_det == 1:
            rospy.loginfo('捕获图像...')
            with self.img_lock:
                self.img_bgr = self.imgmsg_to_cv2(image_msg)
            self.image_ready.set()
            rospy.set_param('/ocr_det', 255)

    def ocr_detection(self):
        if not self.image_ready.wait(timeout=1.0):
            rospy.logerr("超时：未捕获到图像！")
            return ""
        
        with self.img_lock:
            if self.img_bgr is None:
                rospy.logerr("图像为空！")
                return ""
            img_to_process = self.img_bgr.copy()
        
        self.image_ready.clear()
        
        try:
            result, _ = ocr_model(img_to_process)
        except Exception as e:
            rospy.logerr("OCR识别失败: {}".format(str(e)))
            result = []

        combined_text = ""
        count = 0
        if result:
            # 2026-11-01: 原实现只取前 2 行。实测题目常是 3~4 行, 后两行被丢掉后
            # 只剩"现在一共"这种半截话, 模型只能瞎猜(钢笔题 6 轮全错)。
            # 改为取全部行, 由行间距近似还原阅读顺序。
            for temp in result:
                text = temp[1].strip()
                if not text:
                    continue
                combined_text += text + " "
                count += 1
            rospy.loginfo("OCR共识别到 %d 段文本", count)

        final_text = combined_text.strip()
        rospy.loginfo("OCR识别结果: {}".format(final_text))
        return final_text

def handle_ocr_detection(req):
    result = ocr_node.ocr_detection()
    return TriggerResponse(success=True, message=result)

def main():
    rospy.init_node('ocr_node', anonymous=True)
    rospy.set_param('/ocr_det', 255)
    rospy.Service('ocr_detection', Trigger, handle_ocr_detection)
    rospy.loginfo('✅ OCR节点启动完成（优化版：内存直传+零延迟）')
    rospy.spin()

if __name__ == '__main__':
    ocr_model = RapidOCR()
    ocr_node = OCRNode()
    main()

