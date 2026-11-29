#!/bin/bash
### Cartographer 地图保存: pbstream → pgm+yaml
MAP_DIR=$1
MAP_NAME=$2
RES=${3:-0.03}
WS="$HOME/xh_zhou_ws"

source $WS/devel/setup.bash

echo "[$(date '+%H:%M:%S')] 导出 pbstream..."
rosservice call /write_state "filename: $MAP_DIR/$MAP_NAME.pbstream"
sleep 1

echo "[$(date '+%H:%M:%S')] 转换 pgm (${RES}m 分辨率)..."
rosrun cartographer_ros cartographer_pbstream_to_ros_map \
  -pbstream_filename=$MAP_DIR/$MAP_NAME.pbstream \
  -map_filestem=$MAP_DIR/$MAP_NAME \
  -resolution=$RES

echo "[$(date '+%H:%M:%S')] 完成: $MAP_DIR/$MAP_NAME.pgm + $MAP_DIR/$MAP_NAME.yaml"

