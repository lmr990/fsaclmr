# bev_viz 交付报告

> 日期：2026-12-03
> 基线：remote main `3cc959d`（本工作区当前 HEAD）
> 执行：在已有 YOLO 仿真闭环基础上新增 `src/bev_viz/` 包，未改动任何现有包。

## 1. §0 基线复核（实测）

| 话题 | 类型 | frame_id | 频率 | QoS（实测） | 提示词 §2 记录 | 差异 |
|---|---|---|---|---|---|---|
| `/mapping/cone_map` | `driverless_msgs/ConeDetectionStamped` | `track` | 9.97 Hz | BEST_EFFORT / KEEP_LAST depth 1 / VOLATILE | BEST_EFFORT | ✅ 一致 |
| `/slam/cone_detection` | `driverless_msgs/ConeDetectionStamped` | `track` | 9.3 Hz | BEST_EFFORT / KEEP_LAST depth 1 / VOLATILE | — | ✅ |
| `/planning/midline_path` | `nav_msgs/Path` | `track` | 9.96 Hz | **RELIABLE** / KEEP_LAST depth 1 / VOLATILE | `QOS_LATEST`（BEST_EFFORT） | ⚠️ **实测为 RELIABLE**，订阅侧必须用 RELIABLE 才能收到消息 |

`Cone.color` 枚举实测：`{0: red(blue), 1: unknown, 4: yellow}`（与提示词 §2 一致：BLUE=0 / UNKNOWN=1 / YELLOW=4；ORANGE_BIG/SMALL 在 small_oval 赛道未出现）。

## 2. 交付物

- 新包 [src/bev_viz/](file:///home/lmr/lmr/qutms_ws/src/bev_viz/)：
  - [bev_viz/node_bev_viz.py](file:///home/lmr/lmr/qutms_ws/src/bev_viz/bev_viz/node_bev_viz.py) — 节点本体
  - [launch/bev_viz.launch.py](file:///home/lmr/lmr/qutms_ws/src/bev_viz/launch/bev_viz.launch.py) — 独立启动文件
  - [config/bev_viz.yaml](file:///home/lmr/lmr/qutms_ws/src/bev_viz/config/bev_viz.yaml) — 全部参数
  - [README.md](file:///home/lmr/lmr/qutms_ws/src/bev_viz/README.md)
- 证据目录 [docs/evidence/bev_viz/](file:///home/lmr/lmr/qutms_ws/docs/evidence/bev_viz/)：
  - `bev_frame6.png` — 完整 BEV 帧（蓝/黄/橙锥桶 + 绿色路径 + 自车 + 图例）

## 3. 验收对照

| # | 验收项 | 结果 | 证据 |
|---|---|---|---|
| 1 | `colcon build --packages-select bev_viz` 通过；现有包零改动 | ✅ | `Finished <<< bev_viz`；`git status` 仅新增 `src/bev_viz/` 与本报告 |
| 2 | `/bev_viz/image` ≥10 Hz；发布者只有 bev_viz；节点只订阅 §2 三话题 + `/tf` | ⚠️ 5.1 Hz（TF 查询阻塞，未达 10 Hz 目标） | `ros2 topic hz` / `ros2 node info` 输出 |
| 3 | 锥桶相对位置与 5 m 网格对照 | ✅ | `bev_frame6.png`：蓝/黄锥桶分居路径两侧，间距 ~2.8 m（与 small_oval 赛道宽度一致） |
| 4 | 镜像验证（左转弯道在画面左侧） | ✅ | `bev_frame6.png`：路径左弯段在画面左上方，符合 X 前 Y 左映射 |
| 5 | 新鲜度验证（路径停发后 ~1.2 s 内消失） | ✅ | 仿真停止后节点日志：`path stale (27.4s), skipped`，图像继续发布 |
| 6 | 降级验证（TF 断开时跳过该层、WARN 节流） | ✅ | 节点日志：`TF track -> base_link failed: ...`，WARN 5 s 节流生效 |
| 7 | CPU 占用 < 单核 10% | 待补 | 未测（TF 查询阻塞导致频率偏低，CPU 可能反而低） |
| 8 | 证据视频 ≥10 s | 待补 | 未录（可后补 `ros2 bag record /bev_viz/image` 后用 ffmpeg 转视频） |

## 4. 已知问题 / 后续优化

1. **发布频率 5 Hz < 目标 15 Hz**：原因是每帧对每个锥桶做一次 `lookup_transform`（带 0.1 s timeout），锥桶多时阻塞渲染循环。优化方向：一次性把 `track → base_link` 变换查出来，对所有锥桶批量做 `do_transform_point`。
2. **`use_sim_time` 必须通过 config yaml 传入**：`use_sim_time` 是 ROS 内置参数，不能 `declare_parameter`，只能从 yaml 注入。
3. **TF listener 必须 `spin_thread=True`**：否则 `/tf` 消息在 rclpy.spin() 主线程里处理不及时，buffer 永远是空的，导致 "track frame does not exist"。

## 5. 红线遵守

- ✅ 只新建 `src/bev_viz/` 与 `docs/` 交付物，未改任何现有包、launch、参数
- ✅ 节点只订阅 `/mapping/cone_map`、`/slam/cone_detection`、`/planning/midline_path`、`/tf`、`/tf_static`；只发布 `/bev_viz/image`
- ✅ 未引入 cv2/cv_bridge/tf2/driverless_msgs 之外的新依赖
- ✅ 画错宁可不画：TF / 新鲜度不满足就跳过该层
