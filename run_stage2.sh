#!/usr/bin/env bash
# 一键启动 Stage 2 验证：仿真 + cone_graph_slam 节点 + rviz
# 用法：
#   ./run_stage2.sh            # 用默认 small_elevated_oval + urinay
#   ./run_stage2.sh <track> <track_config>   # 自定义赛道
# 按 Ctrl+C 会同时杀掉所有子进程。

set -e

WORKSPACE=/home/lmr/lmr/qutms_ws
# 赛道名对应 eufs_tracks/csv/ 下的 .csv 文件名（不带扩展名）
# 可用: small_oval, SmallCircle, peanut, skidpad, BM_long_straight ...
SIM_TRACK=${1:-small_oval}
SIM_CONFIG=${2:-urinay}

# 颜色输出
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

echo -e "${GREEN}[1/3] source ROS + workspace${NC}"
source /opt/ros/humble/setup.bash
source ${WORKSPACE}/install/setup.bash
# g2o 的 .so 没有 RUNPATH，必须注入
export LD_LIBRARY_PATH=/home/lmr/extern/g2o_install/lib:$LD_LIBRARY_PATH

# 清理上次残留的 rviz/slam 进程（不影响其他终端）
pkill -f "cone_graph_slam_node" 2>/dev/null || true
pkill -f "rviz2" 2>/dev/null || true
sleep 1

echo -e "${GREEN}[2/3] 启动仿真自动驾驶 (track=${SIM_TRACK}, config=${SIM_CONFIG})${NC}"
echo -e "${YELLOW}    终端会输出仿真日志，小车开始自动跑。要停止全部按 Ctrl+C。${NC}"
ros2 launch qutms_eufs_bridge yolo_autonomous_loop.launch.py \
  track:=${SIM_TRACK} track_config:=${SIM_CONFIG} \
  > /tmp/stage2_sim.log 2>&1 &
SIM_PID=$!

# 等仿真起来（最多 20 秒）
echo -n "    等待 /mapping/cone_map 出数据"
for i in $(seq 1 20); do
  if ros2 topic list 2>/dev/null | grep -q "/mapping/cone_map"; then
    echo " OK"
    break
  fi
  echo -n "."
  sleep 1
done

echo -e "${GREEN}[3/3] 启动 cone_graph_slam 节点 (integrated 模式) + BEV viz + GUI${NC}"
ros2 launch cone_graph_slam cone_graph_slam.launch.py \
  odom_source:=integrated \
  > /tmp/stage2_slam.log 2>&1 &
SLAM_PID=$!

# 给 slam 节点 2 秒启动
sleep 2

# 启动 BEV 可视化节点（把 /mapping/cone_map + /graph/cone_map 画成图）
ros2 launch bev_viz bev_viz.launch.py \
  > /tmp/stage2_bev.log 2>&1 &
BEV_PID=$!

sleep 1

# 启动你的 GUI（订阅 /bev_viz/image 显示 BEV 页面）
ros2 launch qutms_test_gui qutms_test_gui.launch.py \
  > /tmp/stage2_gui.log 2>&1 &
GUI_PID=$!

echo ""
echo -e "${GREEN}全部起来了！${NC}"
echo "  - GUI 窗口应该自动弹出，切到 BEV 页面能看到："
echo "      * MAP（彩色圆点）  = 原始锥桶地图（cone_mapper 输出）"
echo "      * GRAPH（金色圆环）= g2o 优化后锥桶（叠加在 MAP 上面）"
echo "      * FRAME（灰点）    = 当前帧 YOLO 检测"
echo "      * PREDICTED（绿线）= 规划中线"
echo "  - 跑几圈后，金色环和彩色点之间的偏移就是回环修正效果"
echo "  - 想看实时数据统计，另开终端："
echo "      ros2 topic echo /graph/stats"
echo "      tail -f /tmp/stage2_slam.log   # 看 optimize / loop 触发"
echo ""
echo -e "${YELLOW}按 Ctrl+C 停止全部${NC}"

# 捕获 Ctrl+C，全部杀掉
cleanup() {
  echo ""
  echo -e "${YELLOW}正在停止所有进程...${NC}"
  kill ${SIM_PID} ${SLAM_PID} ${BEV_PID} ${GUI_PID} 2>/dev/null || true
  pkill -f "cone_graph_slam_node" 2>/dev/null || true
  pkill -f "node_bev_viz" 2>/dev/null || true
  pkill -f "qutms_test_gui" 2>/dev/null || true
  pkill -f "yolo_autonomous_loop" 2>/dev/null || true
  pkill -f "rviz2" 2>/dev/null || true
  echo "完成。日志文件："
  echo "  /tmp/stage2_sim.log   # 仿真输出"
  echo "  /tmp/stage2_slam.log  # slam 节点日志（看 optimize / loop 触发）"
  echo "  /tmp/stage2_bev.log   # BEV 可视化节点日志"
  echo "  /tmp/stage2_gui.log   # GUI 日志"
}
trap cleanup INT TERM

# 等子进程
wait
