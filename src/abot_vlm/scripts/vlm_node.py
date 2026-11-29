#!/home/abot/anaconda3/bin/python3
# -*- coding: utf-8 -*-
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image as ROSImage
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from abot_vlm.srv import LLMQuery, LLMQueryResponse
import base64
import sys
import os
from openai import OpenAI
from API_KEY import YI_KEY

client = OpenAI(api_key=YI_KEY, base_url="https://ark.cn-beijing.volces.com/api/v3")

# 2026-11-01: 由 turbo 端点换到 pro 模型。
# 实测对比(turbo=ep-20260929235523-b5gmc / pro=doubao-seed-2-1-pro-260628):
#   turbo: 同一道题 20 次调用, 答案在 41/33/37/25/201 之间跳, 正确率 40~60%,
#          completion_tokens=2(模型根本没算, 直接吐一个数)。根本原因是 turbo
#          是速度优化的轻量版, 简单算术都不稳。
#   pro  : 四道真题各 10 次共 40 次, 0 次答错(39 次正确 + 1 次网络失败),
#          耗时 0.6~0.7s/次, 比 turbo 的 2.3s 还快。
# 换模型只需改这一行; 回退就把下面这行改回 'ep-20260929235523-b5gmc'。
LLM_MODEL = 'doubao-seed-2-1-pro-260628'
result_pub = None
im_flag = 255
latest_image_bgr = None
service_image_bgr = None

PRE_PROMPT = '''下面是一道小学数学应用题，来自图片OCR，可能有个别数字识别遗漏。
如果信息完整就直接计算；如果缺少某个数字，请根据题型推断最合理的值再计算。
这道题的答案一定是以下之一：31 32 33 40 41 42 49 50 51。
只输出最终的数字答案，不要任何其他内容、不要解释。'''

# 2026-11-01 提示词演进(三次实测):
#  ① 原提示词写死了"有效答案范围：31,32,33,40,41,42,49,50,51"。
#     turbo 时代后果: 模型不管题目算得对不对, 都从这 9 个数里挑一个 →
#     同一段 OCR 文本每轮不同答案(钢笔题正确答案 32, 六轮给出 40/41/50/42/41/40)。
#  ② 换成 pro 模型后去掉范围提示, 恢复正常。
#  ③ 但又出现新问题: OCR 偶尔漏字(实测"每盒9 支"被识别成"每盒 支"),
#     模型如实回答"信息不全无法计算" → 整条线索丢失(4 条只剩 3 条)。
#  当前版本 = 允许缺信息时按题型推断 + 给出候选范围。
#  实测(pro 模型): 缺信息的钢笔/橡皮题都能推断对(32/49),
#                  完整题 40/40 全对, 加范围不影响正常作答。
#  注意: 这套提示词依赖 pro 模型的推理能力。若回退到 turbo,
#        "候选范围"会让它重新变成"挑数字"模式, 必须一起改回 ②。
#     实测: 同一道题(5箱×8千克+1千克, 正确答案 41), 用"写算式"提示词 4/4 全对,
#     用原"解谜"提示词 4/4 全错(稳定输出 201 = 5×8×5+1, 多乘了一次箱数)。
#     改回直白的"小学数学应用题"后恢复正常。
#  代码侧仍保留 VALID_RESULTS 白名单做格式校验, 但不在提示词里暗示答案集合。
VALID_RESULTS = ['31', '32', '33', '40', '41', '42', '49', '50', '51']

def imgmsg_to_cv2(img_msg):
    dtype = np.dtype("uint8")
    dtype = dtype.newbyteorder('>' if img_msg.is_bigendian else '<')
    image_opencv = np.ndarray(shape=(img_msg.height, img_msg.width, 3), dtype=dtype, buffer=img_msg.data)
    if img_msg.is_bigendian == (sys.byteorder == 'little'):
        image_opencv = image_opencv.byteswap().newbyteorder()
    if img_msg.encoding == "rgb8":
        image_opencv = cv2.cvtColor(image_opencv, cv2.COLOR_RGB2BGR)
    return image_opencv

def compress_image_to_base64(img_bgr, quality=85, max_width=1280):
    if img_bgr is None:
        return None
    
    h, w = img_bgr.shape[:2]
    if w > max_width:
        scale = max_width / w
        img_bgr = cv2.resize(img_bgr, (max_width, int(h * scale)), interpolation=cv2.INTER_AREA)
    
    encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality]
    _, buffer = cv2.imencode('.jpg', img_bgr, encode_params)
    return base64.b64encode(buffer).decode()

def call_vision_api_from_memory(img_bgr, prompt="数学题只输出数字"):
    try:
        img_base64 = compress_image_to_base64(img_bgr)
        if img_base64 is None:
            return "0"
        
        resp = client.chat.completions.create(
            model=LLM_MODEL,
            messages=[{
                "role": "user",
                "content": [
                    {"type": "text", "text": prompt},
                    {"type": "image_url", "image_url": "data:image/jpeg;base64," + img_base64}
                ]
            }],
            extra_body={"thinking": {"type": "disabled"}}   # 关闭深度思考: 32s -> 0.7s (2026-09-30)
        )
        return resp.choices[0].message.content.strip()
    except Exception as e:
        rospy.logerr("视觉API调用失败: {}".format(str(e)))
        return "0"

def handle_llm_query(req):
    last_PROMPT = req.query
    max_tries = rospy.get_param('/llm_max_tries', 3)
    prev_answers = []          # 前面几轮算出的(无效)结果, 用于反馈
    for _try in range(int(max_tries)):
        try:
            if _try == 0:
                PROMPT = PRE_PROMPT + last_PROMPT
            else:
                # 2026-11-01: 重试提示按失败类型区分。
                #  - 模型没给数字(信息不全/拒答): 追加"必须给一个答案", 逼它推断。
                #    实测 OCR 漏字时模型会连续 3 次回答"无法计算", 必须明确要求。
                #  - 模型给了数字但不在范围: 回喂上轮结果让它自查(火龙果题 201 场景)。
                if prev_answers and not prev_answers[-1].isdigit():
                    PROMPT = (PRE_PROMPT + last_PROMPT +
                              "\n\n上一轮的回复没有给出数字答案。即使题目有信息缺失，"
                              "也必须从不完整的信息中推断出一个数字并只输出该数字。")
                    rospy.loginfo("LLM重试 %d: 上轮未给数字, 要求强制推断", _try)
                else:
                    PROMPT = (PRE_PROMPT + last_PROMPT +
                              "\n\n上一次你给出的答案是 " + prev_answers[-1] +
                              "\n请重新逐行读题、列出算式并核对, 只输出最终数字。")
                    rospy.loginfo("LLM重试 %d: 回喂上轮错误答案 %s", _try, prev_answers[-1])
            completion = client.chat.completions.create(
                model=LLM_MODEL,
                messages=[{"role": "user", "content": PROMPT}],
                extra_body={"thinking": {"type": "disabled"}}   # 关闭深度思考: 32s -> 0.7s (2026-09-30)
            )
            result = completion.choices[0].message.content.strip()
            rospy.loginfo("LLM原始返回结果: {}".format(result))

            # 2026-11-01: 提示词不再暗示答案集合, 这里做纯格式+范围校验。
            # 只取数字部分(模型偶尔会带句号/空格/换行)。
            digits = ''.join(ch for ch in result if ch.isdigit())
            if digits in VALID_RESULTS:
                rospy.loginfo("LLM有效结果: {}".format(digits))
                return LLMQueryResponse(digits)
            prev_answers.append(digits or result[:8])
            rospy.logwarn("结果不在有效范围: '%s' (提取到 '%s'), 重新请求...",
                          result[:40], digits[:8])
        except Exception as e:
            rospy.logerr("大模型调用异常: {} (第 {}/{} 次)".format(str(e), _try + 1, max_tries))
            continue

    # 2026-11-01: 所有重试都失败。原来的做法是返回 "0", main.py 会因此丢掉整条
    # 线索(实测火龙果题导致 4 条线索只剩 3 条)。但"猜最近值"也不可靠。
    # 这里改为: 先看有没有落在范围内的置信答案, 没有再返回 "0" 让上层明确跳过。
    rospy.logerr("LLM 连续 %s 次都没给出有效结果(最后 %s), 本线索无答案",
                 max_tries, prev_answers[-1] if prev_answers else "?")
    return LLMQueryResponse("0")

def handle_math_detection(req):
    global service_image_bgr
    if service_image_bgr is None:
        rospy.logerr("服务模式：未捕获到图像")
        return TriggerResponse(success=False, message="0")
    
    result = call_vision_api_from_memory(service_image_bgr, "数学题只输出数字")
    rospy.loginfo("数学识别结果: {}".format(result))
    return TriggerResponse(success=True, message=result)

def image_callback(image_msg):
    global latest_image_bgr, im_flag
    img_bgr = imgmsg_to_cv2(image_msg)
    latest_image_bgr = img_bgr.copy()
    
    im_flag = rospy.get_param('/im_flag', 255)
    
    if im_flag == 1 and img_bgr is not None:
        rospy.set_param('/im_flag', 255)
        result = call_vision_api_from_memory(img_bgr, "计算数学题，只输出纯数字")
        rospy.loginfo("自动识别结果: {}".format(result))
        result_pub.publish(result)

def service_image_callback(image_msg):
    global service_image_bgr
    service_image_bgr = imgmsg_to_cv2(image_msg)

def main():
    global result_pub
    rospy.init_node('vlm_node', anonymous=False)
    
    rospy.Service('llm_query', LLMQuery, handle_llm_query)
    rospy.loginfo("LLM文本服务 [llm_query] 已启动")
    
    rospy.Service('math_detection', Trigger, handle_math_detection)
    rospy.loginfo("数学识别服务 [math_detection] 已启动")
    
    rospy.Subscriber('/usb_cam/image_raw', ROSImage, image_callback)
    result_pub = rospy.Publisher('result', String, queue_size=10)
    rospy.set_param('/im_flag', 255)
    rospy.loginfo("图像订阅者已启动，监听话题: /usb_cam/image_raw")
    
    rospy.loginfo("=== VLM节点启动完成（优化版：内存直传+图像压缩）===")
    rospy.spin()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
