#!/home/abot/anaconda3/bin/python3
# -*- coding: utf-8 -*-
'''
Copyright (c) [Zachary]
Author:Zachary
'''
import rospy
from abot_vlm.srv import LLMQuery, LLMQueryResponse
from openai import OpenAI
from API_KEY import *

client = OpenAI(api_key=YI_KEY, base_url="https://ark.cn-beijing.volces.com/api/v3")
pre_PROMPT = '''这是一段话，代表一个数字，需要你根据这段话来解谜出这个相关数字。
只输出最终的答案数字，不要任何其他内容。
有效答案范围：31, 32, 33, 40, 41, 42, 49, 50, 51
例如：如果答案是31，你只输出31'''

MAX_RETRIES = 5
API_TIMEOUT = 10

def handle_llm_query(req):
    last_PROMPT = req.query
    retry_count = 0
    
    while retry_count < MAX_RETRIES:
        try:
            PROMPT = pre_PROMPT + last_PROMPT
            completion = client.chat.completions.create(
                model='doubao-1-5-vision-pro-32k-250115', 
                messages=[{"role": "user", "content": PROMPT}],
                timeout=API_TIMEOUT
            )
            result = completion.choices[0].message.content.strip()
            rospy.loginfo("LLM原始返回结果: {}".format(result))
            
            valid_results = ['31', '32', '33', '40', '41', '42', '49', '50', '51']
            if result.isdigit() and result in valid_results:
                rospy.loginfo("LLM有效结果: {}".format(result))
                return LLMQueryResponse(result)
            else:
                rospy.logwarn("结果无效，重试中... ({}/{})".format(retry_count + 1, MAX_RETRIES))
                retry_count += 1
                rospy.sleep(0.5)
                
        except Exception as e:
            rospy.logerr("大模型调用异常: {} (重试 {}/{})".format(str(e), retry_count + 1, MAX_RETRIES))
            retry_count += 1
            rospy.sleep(0.5)
    
    rospy.logerr("LLM查询失败，已达最大重试次数")
    return LLMQueryResponse("0")

def llm_server():
    rospy.init_node('llm_server', anonymous=False)
    s = rospy.Service('llm_query', LLMQuery, handle_llm_query)
    rospy.loginfo("LLM服务端已启动（优化版）")
    rospy.spin()

if __name__ == "__main__":
    try:
        llm_server()
    except rospy.ROSInterruptException:
        pass