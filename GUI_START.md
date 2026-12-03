# GUI 启动命令

本文只记录启动相关命令。工作区路径请按你的实际位置设置（示例用 `~/qutms_ws`，请覆盖成你自己的工作区根，即包含 `src/`、`install/` 的那一层）：

```bash
export WS="$HOME/qutms_ws"   # 改成你的工作区根目录
```

> 以下所有 `$WS` 即指该工作区根。

## 1. 环境准备（每个新终端都要执行）

```bash
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
```

## 2. 启动 GUI

```bash
ros2 run qutms_test_gui qutms_test_gui
```

或等价的 launch 方式：

```bash
ros2 launch qutms_test_gui qutms_test_gui.launch.py
```

## 3. GUI 内操作

1. 点 **Start Simulator** —— 自动拉起 eufs 仿真 + 控制器（无需另开终端）
2. 等 ROS2 状态变为 CONNECTED（绿色）
3. **Logs** 页看各节点输出，**Nodes / Topics** 页确认节点与话题在线
4. **EMERGENCY STOP** 发布 `/system/shutdown` 并让控制节点闭锁停车；解除需 `/system/reset`（重启仿真）

## 4. 改了代码后必须重编译

GUI 和节点都从 `install/` 运行，改源码后需要重新编译：

```bash
colcon build --packages-select qutms_test_gui
source "$WS/install/setup.bash"
```

重编译后再启动 GUI。注意：GUI 启动时会继承当时的 `PYTHONPATH`，所以**先编译、再开 GUI**，顺序不要反。

## 5. 常见问题

**启动后有残留的仿真进程 / 端口冲突**

```bash
pkill -f gzserver
pkill -f gzclient
```

GUI 自身启动时也会尝试清理残留的 gzserver。

**找不到 `qutms_test_gui`**

```bash
ls "$WS/install/qutms_test_gui"
colcon build --packages-select qutms_test_gui
```

**GUI 起不来但终端无报错**

确认当前终端有图形显示环境（`echo $DISPLAY` 非空）。

## 6. 不通过 GUI 直接启动全链路

仿真 + YOLO 感知 + 规划 + 控制：

```bash
ros2 launch qutms_eufs_bridge yolo_autonomous_loop.launch.py \
  track:=small_oval \
  planner:=urinay
```

常用参数：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `track` | `small_oval` | 赛道名，对应 `eufs_tracks` 中的 world |
| `planner` | `urinay` | `urinay`（Delaunay 中轴）或 `ft`（FaSTTUBe） |
| `shadow_planner` | 空 | 影子规划器，只记录对比不控车 |
| `gazebo_gui` | `false` | 是否打开 Gazebo 3D 窗口 |
| `rqt` | `false` | 是否打开 rqt 手动控制面板 |
| `max_track_width` | `5.0` | urinay 最大边宽 [m]，按赛道调整 |
| `corridor_max_dist` | `3.0` | bridge 走廊保护最大距离 [m] |

八字（skidpad）赛道目前默认链路跑不了，见 `src/README.md` 与规划器说明：
`track:=skidpad` 可以加载世界，但 urinay 的 `allow_intersection: false`
会在中心交叉点断线。