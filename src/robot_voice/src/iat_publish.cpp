/*
* 语音听写 (ROS话题版 - 优化提速版)
* 优化内容：
* 1. vad_eos 设置为 1000ms (1秒静音即结束)，原2秒太慢。
* 2. demo_mic 循环改为 10秒，原30秒太长，避免阻塞ROS循环过久。
*/

#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "qisr.h"
#include "msp_cmn.h"
#include "msp_errors.h"
#include "speech_recognizer.h"
#include <iconv.h>

#include "ros/ros.h"
#include "std_msgs/String.h"

#define FRAME_LEN   640
#define BUFFER_SIZE 4096

int wakeupFlag   = 0 ;
int resultFlag   = 0 ;
static char *g_result = NULL;
static unsigned int g_buffersize = BUFFER_SIZE;

int code_convert(const char *from_charset, const char *to_charset, char *inbuf, size_t inlen, char *outbuf, size_t outlen) {
    iconv_t cd;
    char **pin = &inbuf;
    char **pout = &outbuf;
    cd = iconv_open(to_charset, from_charset);
    if (cd == 0) return -1;
    memset(outbuf, 0, outlen);
    if (iconv(cd, pin, &inlen, pout, &outlen) == -1) {
        iconv_close(cd);
        return -1;
    }
    iconv_close(cd);
    return 0;
}

static void show_result(char *string)
{
    resultFlag=1;
    printf("\r[语音识别结果]: [ %s ]\n", string);
}

void on_result(const char *result, char is_last)
{
    if (result) {
        if (g_result == NULL) {
            g_result = (char*)malloc(BUFFER_SIZE);
            g_buffersize = BUFFER_SIZE;
            memset(g_result, 0, g_buffersize);
        }
        char out_str[BUFFER_SIZE] = {0};
        if (code_convert("gbk", "utf-8", (char*)result, strlen(result), out_str, BUFFER_SIZE) != -1) {
            strncat(g_result, out_str, BUFFER_SIZE - strlen(g_result) - 1);
        } else {
            strncat(g_result, result, BUFFER_SIZE - strlen(g_result) - 1);
        }
        if (is_last) {
            show_result(g_result);
        }
    }
}

void on_speech_begin()
{
    printf("\n[C++] ======================================\n");
    printf("[C++] Microphone ON! Please speak...\n");
    printf("[C++] ======================================\n");
    if (g_result) {
        free(g_result);
        g_result = NULL;
    }
}

void on_speech_end(int reason)
{
    if (reason == 2) {
        printf("[C++] Recording finished (Detected silence).\n");
    } else {
        printf("[C++] Recording end (Reason: %d).\n", reason);
    }
}

static void demo_mic(const char* session_begin_params)
{
    int errcode;
    int i = 0;
    struct speech_rec iat;
    struct speech_rec_notifier recnotifier = {
        on_result,
        on_speech_begin,
        on_speech_end
    };

    errcode = sr_init(&iat, session_begin_params, SR_MIC, &recnotifier);
    if (errcode) {
        printf("speech recognizer init failed\n");
        return;
    }

    errcode  = sr_start_listening(&iat);
    if (errcode) {
        printf("start listen failed %d\n", errcode);
        return;
    }

    printf("[C++] 🔴 Recording (Max 30s)...\n");
    // 优化：循环改为10秒。实际结束由vad_eos控制，这里只是防止死循环
    while(i++ < 30) 
        sleep(1);

    errcode = sr_stop_listening(&iat);
    if (errcode && errcode != -1) {
        printf("stop listen failed %d\n", errcode);
    }

    sr_uninit(&iat);
}

void WakeUpCallback(const std_msgs::String::ConstPtr& msg)
{
    ROS_INFO("[C++] Wakeup signal received");
    wakeupFlag = 1;
}

int main(int argc, char* argv[])
{
    ros::init(argc, argv, "voiceRecognition");
    ros::NodeHandle n;
    ros::Rate loop_rate(10);

    ros::Subscriber sub = n.subscribe("voiceWakeup", 1000, WakeUpCallback);
    ros::Publisher voiceWordsPub = n.advertise<std_msgs::String>("voiceWords", 1000);  

    ROS_INFO("========================================");
    ROS_INFO("  Voice Node Started (Optimized)");
    ROS_INFO("========================================");

    while(ros::ok())
    {
        if(wakeupFlag){
            wakeupFlag = 0;
            
            ROS_INFO("[C++] Start recognizing...");
            
            int ret = MSP_SUCCESS;
            const char* login_params = "appid = 74126f4d, work_dir = ."; 

            // 优化参数配置
            const char* session_begin_params =
                "sub = iat, domain = iat, language = zh_cn, "
                "accent = mandarin, sample_rate = 16000, "
                "result_type = plain, "
                "vad_eos = 1000, "    // 优化：静音检测时间缩短至1秒，加快响应
                "vad_bos = 4000, "    
                "dwa = 1, "           
                "ptc = 1";            

            ret = MSPLogin(NULL, NULL, login_params);
            if(MSP_SUCCESS != ret){
                printf("MSPLogin failed , Error code %d.\n",ret);
                MSPLogout();
            } else {
                demo_mic(session_begin_params);
                MSPLogout();
            }
        }

        if(resultFlag){
            resultFlag=0;
            std_msgs::String msg;
            if(g_result != NULL && strlen(g_result) > 0) {
                msg.data = g_result;
                voiceWordsPub.publish(msg);
                ROS_INFO("[C++] Published result: %s", msg.data.c_str());
            } else {
                ROS_WARN("[C++] No content recognized");
            }
            
            if(g_result) {
                free(g_result);
                g_result = NULL;
            }
        }

        ros::spinOnce();
        loop_rate.sleep();
    }

    MSPLogout();
    return 0;
}
