# Cone Graph SLAM 架构设计文档

> 目标：在现有纯视觉链路（YOLO 锥桶检测 → urinay 规划 → pure pursuit 控制）之上，
> 引入 g2o 图优化后端，对"车位姿 + 锥桶位置"做联合优化，抑制 CGI410（实车）/
> 运动噪声（仿真）带来的漂移。参考 FSLART graph_slam 的思路，但不直接搬代码。

---

## 1. 设计动机

### 1.1 现状问题

当前链路（仿真）：

```
Gazebo RaceCarPlugin ──(200Hz TF, 带 motionNoise)──► track→base_link
YOLO 锥桶检测 ──► cone_mapper(最近邻加权合并) ──► /mapping/cone_map
```

- 位姿完全由 Gazebo 真值（带噪声）给出，**无回环校正**
- `cone_mapper` 是"已知位姿下的最近邻合并"：位姿有误差 → 锥桶贴的位置也有误差 → **误差累积**
- 跑 3-5 圈后，锥桶地图会逐渐偏离真实位置，urinay 规划的中心线也跟着偏

实车场景更严重：
- CGI410 的 GNSS 多径/树冠遮星 → 水平误差 30-50cm
- INS 递推漂移 → 失锁后误差随时间累积
- 没有任何"回到起点"的回环约束

### 1.2 设计目标

| 目标 | 度量 |
|---|---|
| 锥桶地图长期一致性 | 跑 5 圈后锥桶位置误差 < 10cm |
| 位姿漂移抑制 | 回环时位姿修正量 < 20cm |
| 仿真可验证 | 不接实车也能对比"开/关 g2o"的误差 |
| 实车可迁移 | 仿真用 Gazebo 真值，实车换 CGI410，接口不变 |

---

## 2. 总体架构

### 2.1 在现有链路中的位置

```
┌─────────────┐  /slam/cone_detection   ┌──────────────┐
│  YOLO 检测  │ ──────────────────────►│              │
└─────────────┘                        │  cone_mapper │
┌─────────────┐  /odometry/sbg_ekf    │  (最近邻合并) │
│ Gazebo 插件 │ ──────────────────────►│              │
│ /CGI410     │                        └──────┬───────┘
└─────────────┘                               │ /mapping/cone_map
                                              ▼
                                     ┌──────────────────┐
              ★ 新节点 ★              │                  │
              ┌────────────────┐     │  cone_graph_slam │
              │                │────►│  (g2o 图优化)     │
              │  订阅:          │     │                  │
              │  /mapping/cone_map    └────────┬─────────┘
              │  /odometry/sbg_ekf  │            │
              │  (或 track→base_link)│            │ /graph/cone_map (优化后)
              │                │            │ /graph/pose (优化后位姿)
              └────────────────┘            ▼
                                    ┌──────────────────┐
                                    │  cone_id_mapper  │
                                    │  → urinay 规划   │
                                    └──────────────────┘
```

**关键决策**：
- `cone_graph_slam` **不替代** `cone_mapper`，而是在它后面做"精修"
- 输出新话题 `/graph/cone_map` 和 `/graph/pose`，下游规划**可选**订阅优化后的版本
- 保留 `/mapping/cone_map` 作为 fallback，方便 A/B 对比

### 2.2 仿真 vs 实车的接口差异

| 输入 | 仿真 | 实车 |
|---|---|---|
| 位姿预测（里程计边） | Gazebo `/odometry/sbg_ekf`（带协方差） | CGI410 `/gnss/ins`（或 EKF 融合后话题） |
| 锥桶观测（观测边） | YOLO `/slam/cone_detection` | YOLO `/slam/cone_detection`（相同） |
| 地图输出 | `/graph/cone_map` | `/graph/cone_map`（相同） |

→ **算法层完全相同**，只是位姿输入话题名不同（用参数配置）。

---

## 3. 图结构设计

### 3.1 顶点类型

| 顶点 | 类型 | 维度 | 说明 |
|---|---|---|---|
| 位姿顶点 | `VertexSE2` | 3 (x, y, θ) | 车在每个关键帧的位姿 |
| 锥桶顶点 | `VertexPointXY`（带颜色属性） | 2 (x, y) | 锥桶在世界系的位置 |

### 3.2 边类型

| 边 | 连接 | 测量值来源 | 信息矩阵 |
|---|---|---|---|
| **里程计边** | 位姿 i ↔ 位姿 i+1 | `/odometry/sbg_ekf` 的差分 | 按 EKF 协方差取 |
| **观测边** | 位姿 i ↔ 锥桶 j | YOLO 检测的 (x, y, color) | 按检测距离建模（σ ∝ d^1.5） |
| **回环边** | 位姿 i ↔ 位姿 j（j << i） | 回到已知锥桶附近时触发 | 同观测边 |

### 3.3 关键帧策略

- **位姿关键帧**：车移动 > 1.0m 或转向 > 15° 才新增一个位姿顶点（避免冗余）
- **滑窗**：保留最近 **30 个位姿**做局部优化，最旧位姿锚定为固定
- **触发优化**：每累积 10 个新关键帧，或检测到回环时

### 3.4 关联求解（数据关联）

判断"这次看到的锥桶"对应图里哪个已存在的锥桶顶点：

1. **按颜色过滤**（蓝/黄/橙分开匹配）
2. **马氏距离**：`D² = (z - h(x))ᵀ S⁻¹ (z - h(x))`，阈值 χ²(3) = 7.81
3. **最近邻兜底**：马氏距离失败时，用欧氏距离 < 1.5m

### 3.5 鲁棒核

- **Huber 核**（δ = 1.0）：个别误检锥桶不会把整个图拉偏

---

## 4. 话题契约

### 4.1 订阅

| 话题 | 类型 | 频率 | 用途 |
|---|---|---|---|
| `/mapping/cone_map` | `driverless_msgs/ConeDetectionStamped` | 10 Hz | 当前锥桶地图（输入） |
| `/odometry/sbg_ekf` | `nav_msgs/Odometry` | 50 Hz | 位姿预测（输入） |
| `/system/reset` | `driverless_msgs/Reset` | 事件 | 清空图、重新建图 |

### 4.2 发布

| 话题 | 类型 | 频率 | 用途 |
|---|---|---|---|
| `/graph/cone_map` | `driverless_msgs/ConeDetectionStamped` | 10 Hz | 优化后的锥桶地图 |
| `/graph/pose` | `geometry_msgs/PoseStamped` | 20 Hz | 优化后位姿（可选 TF 覆盖） |
| `/graph/stats` | `std_msgs/String` | 1 Hz | 调试：顶点数/边数/最近一次修正量 |
| `/graph/markers` | `visualization_msgs/MarkerArray` | 10 Hz | RViz 可视化（图结构） |

### 4.3 TF

- **不发布**新的 TF——避免和 Gazebo/CGI410 的 TF 冲突
- 下游如果要用优化后位姿，订阅 `/graph/pose` 自己决定

---

## 5. 包结构

```
src/cone_graph_slam/
├── package.xml
├── CMakeLists.txt
├── config/
│   └── graph_slam.yaml          # 参数配置
├── launch/
│   └── cone_graph_slam.launch.py
├── include/cone_graph_slam/
│   ├── graph_manager.hpp        # g2o 图的增删/优化
│   ├── association.hpp         # 数据关联（马氏距离）
│   ├── cone_vertex.hpp          # 自定义锥桶顶点（带颜色）
│   └── types.hpp                # 公共类型
├── src/
│   ├── graph_manager.cpp
│   ├── association.cpp
│   └── node_cone_graph_slam.cpp # ROS 节点封装
└── README.md
```

### 5.1 依赖

| 依赖 | 用途 | 安装 |
|---|---|---|
| `libg2o-dev` | 图优化库 | `apt install libg2o-dev` |
| `Eigen3` | 矩阵运算 | 系统自带 |
| `tf2_geometry_msgs` | TF 变换 | ROS2 Humble |
| `driverless_msgs` | 锥桶消息 | 你已有 |

---

## 6. 关键参数（config/graph_slam.yaml）

```yaml
cone_graph_slam_node:
  ros__parameters:
    # 输入
    cone_map_topic: /mapping/cone_map
    odom_topic: /odometry/sbg_ekf
    output_frame: track

    # 关键帧策略
    kf_translation_threshold: 1.0    # m
    kf_rotation_threshold: 0.26     # rad (15°)
    window_size: 30                  # 滑窗位姿数
    optimize_every_kf: 10            # 每 N 个关键帧触发优化

    # 关联求解
    association_mahal_threshold: 7.81   # χ²(3)
    association_euclid_fallback: 1.5    # m
    observation_sigma_depth: 1.5         # σ ∝ d^1.5

    # 鲁棒核
    huber_delta: 1.0

    # 回环检测
    loop_closure_dist: 3.0           # m，回到已知锥桶附近触发
    loop_closure_min_sep: 20         # 位姿顶点间隔

    # 输出
    publish_rate: 10.0              # Hz
```

---

## 7. 分阶段实施计划

### 阶段 1：仿真骨架（3 天）

- [ ] 建包、CMakeLists 链接 g2o
- [ ] 节点订阅 `/mapping/cone_map` + `/odometry/sbg_ekf`
- [ ] 图结构：位姿顶点 + 锥桶顶点 + 里程计边
- [ ] 输出 `/graph/cone_map`（先不优化，原样转发）
- [ ] 验证：launch 起来，话题通

### 阶段 2：局部优化（3 天）

- [ ] 实现观测边（YOLO 锥桶 → 锥桶顶点）
- [ ] 实现数据关联（马氏距离）
- [ ] 实现滑窗优化（每 10 个关键帧触发）
- [ ] 对比：开/关优化，锥桶位置误差变化
- [ ] 验证：跑 3 圈，`/graph/cone_map` 比 `/mapping/cone_map` 更稳定

### 阶段 3：回环检测（2 天）

- [ ] 回到已知锥桶附近时，添加回环边
- [ ] 验证：跑 5 圈，起点附近的锥桶位置收敛

### 阶段 4：实车适配（2 天）

- [ ] 位姿输入话题参数化（仿真 `/odometry/sbg_ekf` ↔ 实车 CGI410 话题）
- [ ] 初始位姿接口（实车需要外部给初始位姿，不能写死 (0,0,0)）
- [ ] 起跑线参数化（不写死 FSG 坐标）

**总计约 10 个工作日。**

---

## 8. 风险与开放问题

| 风险 | 缓解 |
|---|---|
| g2o 在 50Hz 下计算量过大 | 关键帧策略（1m/15°）减少顶点数；局部优化只动滑窗内 |
| 数据关联错误（误把 A 锥桶当 B 锥桶） | Huber 核 + 颜色过滤 + 马氏距离阈值三道防线 |
| 仿真 Gazebo 真值太好，看不出优化效果 | 故意给 `/odometry/sbg_ekf` 加人为漂移，验证优化能拉回来 |
| 实车 CGI410 话题格式未知 | 阶段 4 才对接，前 3 阶段不依赖实车 |

### 已定决策（2026-12-04）

1. **下游话题切换 → 方案 A**：保留 `/mapping/cone_map`，**不自动切换**。`/graph/cone_map` 只作为优化版本发布，下游规划是否订阅它由 launch 参数手动选择（A/B 对比期）。
2. **不覆盖 TF**：优化后位姿只发 `/graph/pose` 话题，**绝不广播 TF**，避免和 Gazebo / CGI410 的 TF 链冲突。
3. **地图保存/加载**：**本阶段不做**。留作后续迭代（跑一圈建好图、第二圈直接加载的能力），当前版本每次启动从零建图。

---

## 9. 验收标准

- [ ] 仿真跑 5 圈，`/graph/cone_map` 中固定锥桶的位置方差 < 5cm
- [ ] 人为给 `/odometry/sbg_ekf` 加 0.5m 阶跃漂移，g2o 能在 1 圈内拉回
- [ ] 节点 CPU 占用 < 20%（Jetson Orin NX 量级）
- [ ] launch 文件一行切换"开/关 g2o"，方便 A/B 对比
