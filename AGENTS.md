# xh_zhou_ws 协作基线

## 项目概况

ROS Melodic / Catkin 移动机器人竞赛工作空间。仓库目录将部署到香橙派 `~/xh_zhou_ws`。当前仓库来自清理后的压缩包：地图、字体、build/devel、日志已不包含在内。

## 功能包

- `src/robot_slam/`：比赛导航与主状态机；`main.py`、`gap_nav.py`、`param_relief.py`、`clue_sync.py` 等脚本。主导航脚本使用 Python 2。
- `src/abot_slam/`：Cartographer、Hector、GMapping 等 SLAM 启动配置与工具。
- `src/abot_base/`：底盘驱动、IMU、URDF 模型、雷达过滤。
- `src/rplidar_ros/`：RPLIDAR 驱动。
- `src/track_tag/`：相机启动/桥接、AR 标签跟踪。`start.sh` 先启动 Orbbec Astra，等待 `/camera/color/image_raw` 收到消息后再启动 `camera_bridge.launch`。
- `src/abot_find/`、`src/abot_object_detect/`：特征物体查找与目标检测。
- `src/abot_vlm/`：视觉大模型服务节点，Anaconda Python 3。真实 `scripts/API_KEY*.py` 仅保留在本机并由 `.gitignore` 忽略；公开仓库提供 `.example` 模板。
- `src/ocr_detect/`：当前 `ocr_detect.py` 使用 RapidOCR；旧脚本还使用 CnOcr。运行解释器为 Anaconda Python 3。此前随包提供的字体目录已删除，绘制中文 OCR 结果图可能需要另行安装/配置字体。
- `src/TTS_audio/`：WebSocket 文字转语音，Anaconda Python 3。
- `src/robot_voice/`：讯飞语音识别 SDK/ROS 接口。
- `src/gmapping/`、`src/openslam_gmapping/`、`src/slam_gmapping/`：GMapping 算法与 ROS 包。
- `msc/`：讯飞语音 SDK 授权数据，本机保留但不纳入公开仓库；部署时需从本地安全备份单独恢复。

## Python 环境边界

- `robot_slam` 的导航/任务脚本按 Python 2 运行（ROS Melodic 系统环境）。
- `abot_vlm`、当前 OCR 入口 `ocr_detect.py`、`TTS_audio` 使用 Anaconda Python 3；多个脚本 shebang 指向 `/home/abot/anaconda3/bin/python3`。
- `TTS_audio/scripts/TTS.py` 从 `TTS_APPID`、`TTS_TOKEN`、`TTS_UID` 环境变量读取语音服务凭据。
- 修改节点或启动命令时保留这两个运行时边界；不要把 Anaconda 环境误用于 ROS Melodic 的 Python 2 节点。

## 常用命令与依赖

在香橙派上完成部署与编译后：

```bash
cd ~/xh_zhou_ws
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash
```

- 竞赛整车入口：`bash ~/xh_zhou_ws/start.sh`。它启动底盘/IMU、导航、多目标任务、相机、VLM、OCR 和语音节点。依赖 ROS Melodic、Orbbec 工作空间 `~/orbbec_ws`、Anaconda Python 3 环境及各节点的运行时依赖。
- 建图入口：`bash ~/xh_zhou_ws/gmapping_joy.sh`，启动底盘、`robot_slam/gmapping.launch`、RViz 和键盘/手柄控制。另有 `cartographer.sh`。
- `robot_slam/launch/navigation.launch` 默认加载 `robot_slam/maps/car1_map.yaml`。本次源包中的地图已按用户要求移除；导航和比赛启动前必须重新提供匹配地图及 YAML。

## 已知待办/约束

1. 上车部署时把工作空间放到 `~/xh_zhou_ws`；删除旧 `build/`、`devel/` 后执行 `catkin_make`，并更新香橙派 `~/.bashrc` 中指向旧路径的 source 行。
2. AMCL 核对：旧 `fix_amcl_params.sh` 写入 `odom_alpha1=0.5`、`odom_alpha4=0.5`、`laser_max_beams=720`、`laser_likelihood_max_dist=0.5`。当前 `robot_slam/launch/include/amcl.launch.xml` 已有前两个值，但后两个分别为 250 和 0.8；待实车方案确认是否调整。
3. 地图和 OCR 字体目录已删除；补回地图后再运行导航。需要中文 OCR 可视化时，为结果绘图安装/配置字体。
4. 保留历史备份供后续确认：`src/robot_slam/scripts/main(复件).py`、`main(另一个复件).py`、`src/abot_base/lidar_filters/params/box_filter.yaml.broken_0930`。
5. 本机真实 `API_KEY.py`、`API_KEY_DOUBAO.py` 和 `msc/` 数据已排除在版本控制外；新部署需按 `.example` 模板配置密钥并恢复所需 SDK 数据。TTS 节点需配置 `TTS_APPID`、`TTS_TOKEN`、`TTS_UID`。
6. 当前 Windows 工作区未运行 ROS Melodic；Catkin 编译和相机/底盘实机验证需在香橙派完成。
