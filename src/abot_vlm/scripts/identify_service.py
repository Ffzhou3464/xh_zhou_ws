#!/home/abot/anaconda3/bin/python3
# -*- coding: utf-8 -*-
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image as ROSImage
from std_srvs.srv import Trigger, TriggerResponse
import base64
import sys
from openai import OpenAI
from API_KEY import YI_KEY

client = OpenAI(api_key=YI_KEY, base_url="https://ark.cn-beijing.volces.com/api/v3")
img_bgr = None
img_ready = False

def imgmsg_to_cv2(img_msg):
    """ROS图像转OpenCV格式 - 优化版"""
    dtype = np.dtype("uint8")
    dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')
    image_opencv = np.ndarray(shape=(img_msg.height, img_msg.width, 3), dtype=dtype, buffer=img_msg.data)
    if img_msg.is_bigendian == (sys.byteorder == 'little'):
        image_opencv = image_opencv.byteswap().newbyteorder()
    if img_msg.encoding == "rgb8":
        image_opencv = cv2.cvtColor(image_opencv, cv2.COLOR_RGB2BGR)
    return image_opencv

def image_callback(image_msg):
    """摄像头回调：缓存图像到内存"""
    global img_bgr, img_ready
    img_bgr = imgmsg_to_cv2(image_msg)
    img_ready = True

def doubao_vision_api():
    """视觉API调用 - 内存直接处理"""
    global img_bgr, img_ready
    
    if not img_ready or img_bgr is None:
        rospy.logerr("图像未就绪！")
        return "0"
    
    try:
        _, buffer = cv2.imencode('.jpg', img_bgr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        img_base64 = base64.b64encode(buffer).decode()
        
        resp = client.chat.completions.create(
            model="doubao-1-5-vision-pro-32k-250115",
            messages=[{"role":"user","content":[{"type":"text","text":"计算数学题，只输出纯数字"},{"type":"image_url","image_url":"data:image/jpeg;base64,"+img_base64}]}],
            timeout=10
        )
        res = resp.choices[0].message.content.strip()
        rospy.loginfo("结果: "+res)
        return res
    except Exception as e:
        rospy.logerr(f"API调用失败: {e}")
        return "0"

def handle_identify(req):
    """服务回调：直接触发识别"""
    result = doubao_vision_api()
    return TriggerResponse(success=True, message=result)

def main():
    rospy.init_node('identify_node')
    rospy.Subscriber('/usb_cam/image_raw', ROSImage, image_callback)
    rospy.Service('identify_service', Trigger, handle_identify)
    rospy.loginfo("图像识别服务已启动（内存模式）")
    rospy.spin()

if __name__ == '__main__':
    main()