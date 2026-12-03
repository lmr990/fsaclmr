# bev_viz

BEV (bird's-eye view) 可视化节点。**只订阅不发布控制**——把锥桶地图 + 规划路径渲染成一张 bgr8 图像话题，供录包、剪辑、调试使用。

## 话题接口

### 订阅

| 话题 | 类型 | QoS | 用途 |
|---|---|---|---|
| `/mapping/cone_map` | `driverless_msgs/ConeDetectionStamped` | BEST_EFFORT depth 1 | 累积锥桶地图（MAP 层，白圈圆点） |
| `/slam/cone_detection` | `driverless_msgs/ConeDetectionStamped` | BEST_EFFORT depth 1 | 当前帧检测（FRAME 层，实心小点） |
| `/planning/midline_path` | `nav_msgs/Path` | **RELIABLE** depth 1 | 规划中线（PREDICTED 层，绿色折线） |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | 默认 | 坐标变换 |

> ⚠️ **`/planning/midline_path` 实测是 RELIABLE**（urinay_path_bridge 发布），不是 BEST_EFFORT。订阅侧必须匹配，否则收不到消息。

### 发布

| 话题 | 类型 | 频率 | 用途 |
|---|---|---|---|
| `/bev_viz/image` | `sensor_msgs/Image` (bgr8) | `rate_hz`（默认 15 Hz） | BEV 渲染结果 |

**不发布到任何 `/control/*`、`/planning/*`、`/mapping/*` 话题**（红线）。

## 坐标系

- 渲染坐标系：`base_link`（REP-103：X 前、Y 左）
- 像素映射（写死，防镜像）：
  - `px = cx - y * scale`（Y 左 → 画面右）
  - `py = cy - x * scale`（X 前 → 画面上）
- 自车原点在画布 `(宽 50%, 高 82%)`，车头朝上
- 默认视野：前方 24 m、后方 4 m、左右 ±14 m

## 新鲜度策略（wall-clock）

按 spec 用 **wall-clock**（与 safety_watchdog 同款），不用 ROS/sim time：

| 层 | 超时 | 行为 |
|---|---|---|
| 路径 | > 1.0 s 没收到 | 不画路径 |
| 锥桶层 | > 2.0 s 没收到 | 不画该层 |
| TF 查不到 | — | 跳过该点，WARN 节流（≤1 次 / 5 s） |

宁可空画，不画过期数据。

## 参数（config/bev_viz.yaml）

| 参数 | 默认 | 说明 |
|---|---|---|
| `rate_hz` | 15.0 | 发布频率 |
| `width` / `height` | 640 / 360 | 画布尺寸 |
| `forward_m` / `back_m` / `side_m` | 24 / 4 / 14 | 视野范围 [m] |
| `show_map_layer` / `show_frame_layer` / `show_path_layer` / `show_trajectory_layer` | true | 各层开关 |
| `map_topic` / `frame_topic` / `path_topic` / `out_topic` | 见上表 | 话题名 |
| `base_frame` / `fixed_frame` | `base_link` / `track` | 坐标系 |
| `path_freshness_sec` / `cone_freshness_sec` | 1.0 / 2.0 | 新鲜度超时 |
| `traj_keep_sec` / `traj_sample_hz` | 30.0 / 5.0 | 历史轨迹 |

## 使用

```bash
# 仿真已在跑的前提下：
ros2 launch bev_viz bev_viz.launch.py

# 查看图像：
ros2 run rqt_image_view rqt_image_view /bev_viz/image

# 录包（含 BEV 图像）：
ros2 bag record /bev_viz/image /mapping/cone_map /planning/midline_path
```

## 验收要点

1. `colcon build --packages-select bev_viz` 通过
2. `/bev_viz/image` 在输入存在时 ≥10 Hz
3. 节点只订阅三话题 + `/tf`，只发布 `/bev_viz/image`
4. 路径停发后 ~1.2 s 内路径线消失，锥桶仍在
5. TF 断开时对应层跳过，节点不崩溃
