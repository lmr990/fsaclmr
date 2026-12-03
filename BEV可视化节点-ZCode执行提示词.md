# ZCode 执行提示词 — bev_viz：锥桶+路径 BEV 可视化节点

> 背景：参考北理 SmartShark 比赛视频右下角的自车视角 BEV 小窗（深色底、双色锥桶、绿色规划路径、OBSERVED/PREDICTED 图例），给本项目加同类功能。数据在现有栈里全是现成的，本任务只新增一个**只订阅、不发布任何控制/规划话题**的渲染节点，把锥桶地图 + 规划路径画成图像话题，供录包、剪辑和调试使用。
> 基线：当前 remote main `3cc959d`。§2 的锚点已由 Muse 在该基线上核过代码；执行时仍须按 §0 先实测复核。

## 0. 基线复核（动手前先做，结论写进交付报告）

在当前 main 上用一次仿真运行或已有 rosbag 回放，实测确认下列锚点（与提示词不符时**以实测为准**并在报告中标出差异）：

- `/mapping/cone_map` 的消息类型与 `header.frame_id`
- `/planning/midline_path` 的消息类型与 `header.frame_id`
- `slam/cone_detection` 的消息类型与 `header.frame_id`
- 三个话题各自的发布频率（`ros2 topic hz`）与 QoS（`ros2 topic info -v`）

## 1. 交付物

- 新包 `src/bev_viz/`（ament_python，与 cone_mapping 同风格），含：
  - `bev_viz/node_bev_viz.py` — 节点本体
  - `launch/bev_viz.launch.py` — 独立启动文件（**不**挂进任何现有 launch）
  - `config/bev_viz.yaml` — 全部参数
  - `README.md` — 话题表、参数表、使用方法
- 交付报告 `docs/bev_viz_report.md` + 证据目录 `docs/evidence/bev_viz/`（样例 PNG ≥2 张、回放视频 ≥10 s）

## 2. 已核锚点（基线 3cc959d）

| 数据 | 话题 | 类型 | 备注 |
|---|---|---|---|
| 累积锥桶地图 | `/mapping/cone_map` | `driverless_msgs/ConeDetectionStamped` | cone_mapping 以 10 Hz 发布，QoS = `driverless_common.QOS_LATEST`（BEST_EFFORT / KEEP_LAST 1）；header 透传自检测链，frame 实测为准 |
| 本帧检测 | `slam/cone_detection` | `driverless_msgs/ConeDetectionStamped` | cone_mapping 的输入，即"当前帧看到的锥桶" |
| 规划路径 | `/planning/midline_path` | `nav_msgs/Path` | urinay bridge 发布，`map_frame` 参数默认 `track`；桥内 `path_timeout_sec` = 1.0 |

- `Cone` 结构：`location`（geometry_msgs/Point）+ `color`（uint8 枚举：BLUE=0、UNKNOWN=1、ORANGE_BIG=2、ORANGE_SMALL=3、YELLOW=4）。
- OpenCV 在本仓已有先例（yolo 检测节点用 cv2），不算新依赖。

## 3. 节点规格

### 3.1 订阅与坐标变换
- 订阅上表三个话题，QoS 统一用 `driverless_common.common.QOS_LATEST`（直接 import，与发布方对齐）。
- 渲染坐标系固定为 `base_link`（自车系）：每帧渲染时用 tf2 把各话题数据按其 `header.frame_id` + 时间戳变换到 `base_link`。
- 某一路 TF 查不到 → 跳过该层、节流 WARN（≤1 次/5 s），**不许**崩溃、不许拿错误坐标硬画。
- 路径新鲜度：最新路径消息距今 > **1.0 s**（与 bridge 的 path_timeout 对齐）→ 不画路径；锥桶层同理 > 2.0 s 不画该层。宁可空画，不画过期数据。

### 3.2 画面（默认参数，全部可配）
- 画布 640×360（bgr8），深色底（RGB 约 #0B1526），5 m 间隔淡网格。
- 自车原点在画布（宽 50%，高 82%）处，车头朝上。覆盖范围：前方 24 m、后方 4 m、左右各 ±14 m（参数 `forward_m / back_m / side_m`）。
- **坐标映射写死如下，防镜像**：base_link 为 X 前、Y 左（REP-103）。像素坐标：`px = cx − y·scale`，`py = cy − x·scale`（scale 由覆盖范围与画布尺寸算出，x/y 同比例）。
- 锥桶按 `color` 枚举上色（BGR 自行对应）：BLUE→蓝、YELLOW→黄、ORANGE_BIG→深橙、ORANGE_SMALL→浅橙、UNKNOWN→灰。两层画法区分：
  - 地图层（`/mapping/cone_map`）：半径 7 px 圆点 + 白色外圈；
  - 本帧层（`slam/cone_detection`）：半径 4 px 实心圆点。
  两层可各带开关参数，默认都开。
- 路径：薄荷绿（RGB 约 #3DDC97）折线，线宽 4 px、圆头连接，只画落在画布内的部分。
- 车体标记：原点处白色小三角（指向画面上方），后方拖一条白色虚线历史轨迹——轨迹点由每帧把 base_link 原点变换到路径所在固定系（如 `track`）采样保存（5 Hz、保留最近 30 s），再变回当前自车系绘制；固定系 TF 不可用时自动跳过轨迹层（参数可关）。
- 图例（左下或右下，英文小字，与参考视频同款排版）：`— 5 m` 比例尺、`○ MAP`（白圈圆点 = 地图层）、`● FRAME`（实心小点 = 本帧层）、`— PREDICTED`（绿色路径）。
- 可选参数 `show_speed`：默认关。本期不做遥测条（速度/G 值曲线不在范围内）。

### 3.3 发布
- 唯一发布：`/bev_viz/image`（`sensor_msgs/Image`，bgr8），定时器驱动，默认 15 Hz（参数 `rate_hz`），用各话题最新缓存渲染；无任何输入时发布只有底+网格+图例的空帧。
- 除 `/tf` 订阅外，节点不得订阅或发布任何其他话题（验收要查）。

## 4. 验收标准（逐项自报，附证据）

1. `colcon build --packages-select bev_viz` 通过；`git status` 证明除新包与 docs 交付物外，**现有包零改动**。
2. 仿真运行或 bag 回放下：`/bev_viz/image` 在输入存在时发布频率 ≥10 Hz；`ros2 topic info /bev_viz/image -v` 显示发布者只有 bev_viz；`ros2 node info` 显示节点只订阅 §2 三话题 + `/tf`、只发布 `/bev_viz/image`。
3. **对图验证**：同一时刻 RViz 俯视图截图与 bev_viz 样例帧并排存入证据目录；锥桶相对位置与 5 m 网格对照，偏差 ≤0.5 m；路径位于两排锥桶之间。
4. **镜像验证**：仿真里让车左转，样例帧/视频中路径须向**左**弯（附左转片段截图或视频时间点）。
5. **新鲜度验证**：回放中停掉路径来源（或用无路径段的 bag），路径线须在约 1.2 s 内从画面消失，锥桶仍在，节点不崩溃、图像继续发布。
6. **降级验证**：断开 TF 来源（或只给本帧检测一路输入）时对应层跳过、节点存活、WARN 节流生效。
7. **成本**：回放主机上报告节点 CPU 占用（`top`/`ps` 快照），640×360@15 Hz 目标 < 单核 10%。
8. 证据视频 ≥10 s：由回放 `/bev_viz/image` 生成（一次性脚本生成即可，脚本不进包），画面中锥桶随车移动、路径实时弯曲。

## 5. 红线

- 只新建 `src/bev_viz/` 与 docs 交付物；不改任何现有包、launch、参数文件。
- 节点只订阅不干预：禁止向 `/planning/*`、`/control/*`、`/mapping/*` 等现有话题发布任何消息。
- 不引入 cv2、cv_bridge、tf2、driverless_msgs 之外的新依赖。
- 画错宁可不画：TF/新鲜度不满足就跳过该层，禁止用单位阵或旧数据冒充。
- 不做遥测条、速度曲线、视频合成——本期只交付 BEV 图像话题本身。
