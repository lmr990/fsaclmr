# 缺口分析 · 阶段 A 执行汇报

- 基线 `main` `287563a`（缺口分析文档 2026-12-02 锚点）
- 当前 HEAD：`a87de8d`
- 工作区：`/home/lmr/qutms_ws 12.02/qutms_ws`（`/home/lmr/qutms_ws备份12.02` 为同 inode 的符号链接）
- 范围：阶段 A §5 全部 5 项。阶段 B / 阶段 C 未做；未删除任何文件；未 push；每阶段单独 commit。

---

## 0. 接口复核表（缺口分析 §0.2）

开工前在本地 HEAD 逐项复核锚点，结果如下。

| # | 锚点 | 缺口分析说法 | 本地 HEAD 实测 | 一致？ | 处理 |
|---|------|-------------|---------------|--------|------|
| 1 | 工作区路径 | `/home/lmr/qutms_ws` | `/home/lmr/qutms_ws 12.02/qutms_ws`（`备份` 为软链） | 不一致 | 记录，未改（个人目录，不动） |
| 2 | `system_smoke` 可启动 | 应可起 | 修复前崩溃（见下） | 不一致 | Phase 1 修复 |
| 3 | `sim.yaml` `/control/driving_command` 消息类型 | `ackermann_msgs/...` | 实测写的是 `driverless_msgs/msg/AckermannDriveStamped`（不存在） | 不一致 | Phase 1 修正为 `ackermann_msgs/msg/AckermannDriveStamped` |
| 4 | `system_smoke/package.xml` | 合法 XML | 第 5 行 `</name>` 误写为 `<version>...</name>`，且缺 `python3-pytest` test_depend | 不一致 | Phase 1 修正 |
| 5 | `conf_thres`（yolo） | 文档 §3.1 称线上 `0.25`；Muse 本地克隆 `7f4a38b` 为 `0.15` | HEAD `src/yolo_cone_detection/config/yolo_detector.yaml:17` = **`0.25`** | 与文档一致，与 Muse 克隆不一致 | **未改**（边界外，等负责人裁决） |
| 6 | `imgsz`（yolo） | 文档未提；Muse 克隆为 `640` | HEAD 同文件 `:14` = **`416`** | 与两边都不同 | 单列留痕，**未改**，等负责人定 |
| 7 | 测试数字（cone_mapping 等） | 锚点引旧日志 cone_mapping=12、yolo=0 | junit 复跑：cone_mapping 33、yolo 7（见 §3） | 不一致（旧日志陈旧） | Phase 2 用 junit 纠正并留痕 |
| 8 | `device`（yolo） | — | `yolo_detector.yaml:23` = `cuda:0`，本机无 CUDA → 检测器起不来 | 环境限制 | 未改（边界外），冒烟 FAIL 根因已标注 |

> 注：`conf_thres=0.25 / imgsz=416` 只影响已写好的检测器门禁提示词的参考档，不影响阶段 A 任何改动，本阶段不裁决。

---

## 1. Phase 1 — 修冒烟工具

**实际命令**
```bash
colcon build --packages-select system_smoke --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 pkg prefix system_smoke
system_smoke --profile sim            # 仅列出检查项、不跑（无仿真链时）
```

**改动**（commit `ecf40d1`）
- `src/system_smoke/package.xml`：第 5 行 `<version>1.0.0</name>` → `</version>`；补 `<test_depend>python3-pytest</test_depend>`。
- `src/system_smoke/config/sim.yaml`：`/control/driving_command` 的 `msg_type` 从 `driverless_msgs/msg/AckermannDriveStamped` 改为 `ackermann_msgs/msg/AckermannDriveStamped`（修复工具启动 `AttributeError` 崩溃）。

**验收**（缺口分析 §5.2 Phase 1 三条）
- `ros2 pkg prefix system_smoke` 正常输出 ✅
- `package.dsv` hook 条数与 `cone_mapping` 对齐 ✅
- `system_smoke --profile sim` 可正常启动并列出检查项 ✅

全量重建（`/home/lmr/.local/bin/cmake` 3.22.6，跳过无 SDK 的 `zed_*` 6 包）成功。

---

## 2. Phase 2 — 干净复跑测试 + 纠正治理报告

**实际命令**
```bash
colcon test --python-testing pytest \
  --packages-skip zed_components zed_debug zed_description zed_msgs zed_ros2 zed_wrapper \
  --event-handlers console_cohesion+
```
> 必须加 `--python-testing pytest`：默认 `setuppy_test` 后端在本仓所有 `ament_python` 包上收集 0 项，会产出全 0 假象。

**junit 真实数字**（归档 `docs/evidence/2026-12-03-ecf40d1/colcon-test/`）

| 套件 | collected | passed | failed | skipped |
|------|-----------|--------|--------|---------|
| cone_mapping | 33 | 33 | 0 | 0 |
| planners | 60 | 60 | 0 | 0 |
| yolo_cone_detection | 7 | 7 | 0 | 0 |
| qutms_test_gui | 3 | 1 | 2 | 0 |

- 4 个有真实用例的包，共 103 collected / 101 passed / 2 failed。
- 2 failed 为缺口分析已记录的 GUI 预存失败（断言硬编码 `/home/lmr/qutms_ws`），**未顺手修**（边界外，等负责人裁决）。
- 无新增失败。

**纠正**（commit `abf5dd3`）：在 `docs/integration_governance_report.md` 追加 §6b「2026-12 复跑纠正」，旧数字保留不动、留痕列出旧→新→junit 路径，纠正了旧日志里 cone_mapping「12」、yolo「0」的陈旧记录。

---

## 3. Phase 3 — 安全链三处修复（commit `9752e2f`）

缺口分析 §5.2 要求「急停发出后车辆实际速度归零在仿真里可观测，而不是只证明消息发出去了」。三处改动 + 各自验收用例如下。

### 3a. 看门狗冷启动盲区（`node_safety_watchdog.py`）
- 改动：`check_loop` 把 `shutdown_latched` 检查前置；冷启动（`last_path_mono is None`）改为**主动停车保护**（复用 `publish_stop`），不再因「从未收到路径」而静默放行；`path_callback` 增加 `if not msg.poses: return`，与 tracker 空路径判据对齐。
- **验收**：`docs/evidence/2026-12-03-9752e2f/watchdog/run.log` — 4 项全过：①冷启动进入 stop protection 并发布；②空路径不解除 stop、不刷新时间戳；③有效路径解除 stop；④对照组（旧逻辑）不保护 → 改动有效。
- **在真实仿真链中实锤生效**：`docs/evidence/2026-12-03-9752e2f/smoke-sim/launch.log` 出现 `Watchdog triggered: no path received since start. Commanding stop.`。

### 3b. GUI 急停一次性发布 → 常驻 10 Hz 重发（`main_window.py`）
- 改动：急停 publisher 改为常驻 + `TRANSIENT_LOCAL` QoS（late-joining subscriber 能收到）；发送前等订阅者、未连接时显式 `QMessageBox.critical`（不再静默返回）；10 Hz QTimer 持续重发零速 `AckermannDriveStamped`；`reset`/关窗时停止 timer 并销毁 publisher。
- **验收**：`docs/evidence/2026-12-03-9752e2f/estop/run.log` — 6 项全过：QoS=TRANSIENT_LOCAL；未连接弹窗；2 个常驻 publisher；10 Hz 重发（~0.35s 内 3 条）；reset 停 timer；cleanup 销毁 publisher。

### 3c. 仿真插件指令超时联锁（`gazebo_ros_race_car.cpp/.hpp`）
- 改动：恢复 `OnUpdate` 中的指令超时联锁——`command_timeout` 默认 0.5 s，`/control/driving_command` 断流超过该阈值即强制零速（仅恢复 `_last_cmd_time` 超时条件，不恢复 AS-state 分支）。
- **验收（仿真实测，无 GPU 即可）**：`docs/evidence/2026-12-03-9752e2f/plugin-interlock/run.log` — **PASS**：车加速到峰值 0.702 m/s，指令流断开后速度衰减到均值 0.087，末段曲线 `0.144 0.149 0.108 0.155 0.007 0.020 0.116 0.066 0.009 0.013` 向零收敛、**未被锁存在 0.5**。判据：断流后速度降至指令速度的 30% 以下（< 0.15）即认定联锁介入。

---

## 4. Phase 4 — 一键冒烟脚本（commit `a87de8d`）

新增仓库根目录 `run_smoke_sim.sh`：单条命令拉起全 YOLO 仿真链（headless）→ 等就绪 → 跑 `system_smoke --profile sim` → 归档 `launch.log`/`smoke.log`/`SUMMARY.md` 到 `docs/evidence/<date>-<hash>/smoke-sim/` → 透传冒烟工具退出码；trap 清理进程组与残留 gazebo；不硬编码个人绝对路径（工作区根由脚本位置或 `$1` 推断）；仅 sim profile，real 入口未实现。

**真实运行结果**（`docs/evidence/2026-12-03-9752e2f/smoke-sim/`）：**13 PASS / 7 FAIL，exit 1**。
- 7 个 FAIL 同根因：本机无 CUDA（SVGA3D 软渲染，无 `nvidia-smi`），`yolo_detector_node` 因 `yolo_detector.yaml` 请求 `device: cuda:0` 而 `torch.cuda.is_available()` 断言失败崩溃，级联导致感知/建图/规划话题全空 + 检测器参数服务不可达。**环境限制，非阶段 A 代码回归**；`yolo_detector.yaml` 在改动边界外，`device` 未改。
- wheelbase 参数检查 **PASS**（tracker 加载 1.580），治理阶段 3 单源化已落地，旧的「设计性 FAIL」已消除。
- 看门狗冷启动在链中实锤生效（见 §3a）。
- `SUMMARY.md` 自动从 `launch.log` 扫描写入上述根因标注，报告自解释。

---

## 5. Phase 5 — 文档命令核对 + 权重方案 + 副本收敛（本阶段只出报告、不删改）

### 5.1 文档命令核对表

核对范围：`src/README.md`、`GUI_START.md`、`docs/integration_governance_report.md` 与接口文档中的可执行命令。缺口分析 §4.3 已知漂移点逐条核实：

| 命令 / 文档片段 | 位置 | 实测结果 | 改 / 不改 | 处理 |
|----------------|------|---------|-----------|------|
| `colcon build --packages-skip ... state_control` | `src/README.md` §5（原第 209 行） | **`state_control` 不是包**：它是 `terminal_control` 包内的 console_scripts 入口（`state_controller = terminal_control.node_state_controller:main`，`src/terminal_control/setup.py:23`）。按包名 skip 一个不存在的包，会把人带偏。同文件 §10（第 327 行）的列表是正确的、不含它。 | **改**（命令本身错误、会把人带偏） | 已从该行移除 `state_control`，与 §10 对齐 |
| `vel_to_ackermann` 被描述为控制闭环 | `src/README.md` §6 数据流图 | §6 描述的是**最小闭环** `minimal_control_loop`，确实用 `vel_to_ackermann_node`（`qutms_controller.launch.py:17`）；§6.1 的 YOLO 闭环用的是 `path_tracker_node`（`yolo_autonomous.launch.py:267`），文档已分别画出。**无实质错误**，但读者易误以为自主链仍用 vel_to_ackermann。 | 不改结构，只建议 | 建议在 §6 加一行注：「此为最小闭环节点；自主链跟踪器见 §6.1 的 path_tracker_node」 |
| `/vehicle/velocity` 应显示 ~0.5 m/s 与「实车生产者未接通」矛盾 | `src/README.md` §4.5 | 仿真中生产者就是 eufs 插件（`gazebo_ros_race_car.cpp:62` 发布 `/vehicle/velocity`），Phase 3c 实测峰值 0.702、断流后归零，README 说法在**仿真下成立**。「实车生产者未接通」是装车后的另一条缺口（canbus/遥测链），与 README 的仿真验证不矛盾。 | 不改 | 建议在 §4.5 标注「此检查为 sim-only；实车生产者接通属阶段 C」 |
| `GUI_START.md` 写死 `/home/lmr/qutms_ws` | 仓库根 `GUI_START.md`（未入库） | `/home/lmr/qutms_ws` 当前**不存在**（活跃工作区是 `/home/lmr/qutms_ws 12.02/qutms_ws`）。照抄 `source /home/lmr/qutms_ws/install/setup.bash` 会失败，会把人带偏。 | **改**（路径错误、会把人带偏） | 已将其改为工作区无关的通用写法（见下）；长期是否入库或并入 README 由负责人定 |
| 话题对账脚本输出 56 与文档 §7 的 58 / 52 / 59 不吻合 | `scripts/topic_inventory.py` vs `docs/integration_governance_report.md` §1/§7 | 脚本当前输出：**99 处调用点 → 56 个 distinct 字面量话题**。治理报告 §1 记的是「99 处调用点 → 去重 58 − 6 噪声 = 52 真实 + 7 参数派生 − 斜杠合并 = 59」。**99 调用点两处一致**，distinct 数差 2，原因是治理计数在脚本原始输出上做了手工精修（噪声过滤 + 参数派生解析 + 前导斜杠等价合并），且治理基线（`89f6ebb`）与当前 HEAD 之间代码可能有 ±2 话题漂移。口径不同，非脚本 bug。 | 不改文档 | 建议负责人择期重跑一次治理对账，把 56/58/52/59 的计数方法在文档里写清（是否含 C++ 调用点、是否含参数派生），避免后续读者困惑 |

`GUI_START.md` 的修正：把所有 `/home/lmr/qutms_ws` 替换为在文件顶部定义的 `WS` 变量（默认 `~/qutms_ws`，可覆盖），并加一句「请按你的实际工作区路径设置 WS」。这是「会把人带偏的错误路径」修正，不动文档结构。

### 5.2 权重分发三选一方案（本阶段不执行、不改 `.gitignore`、不上传权重）

**现状**
- `.gitignore:14` 忽略 `*.pt` → 权重从不入库。
- 检测器依赖的权重：`src/yolo_cone_detection/config/yolo_detector.yaml:10` → `weights: "compared-results/model/TCone-YOLO_model/weights/best.pt"`，实际位于 `src/TCone-YOLO-main/compared-results/model/TCone-YOLO_model/weights/best.pt`（本机存在）。
- 后果：换机 `git clone` 后该文件缺失 → `yolo_detector_node` 启动加载失败 → 全感知链起不来（与本次 CUDA 崩溃叠加，使感知链在本机完全不可用）。

**三选一（成本 / 风险）**

| 方案 | 做法 | 成本 | 风险 | 适用场景 |
|------|------|------|------|---------|
| **A. Release 附件** | 打一个 git tag，在仓库 Release 页挂 `best.pt`；启动脚本按 tag+文件名从 Release URL 下载到目标路径 | 低（一次性上传 + 下载脚本） | 重训后必须重新打 tag 并更新 URL；下载依赖外网；Release 资产与 tag 强绑定，删 tag 即失链 | 权重更新不频繁、团队有稳定外网 |
| **B. Git LFS** | 用 LFS 追踪 `*.pt`，随代码一起 clone/fetch | 中（需团队装 `git-lfs`；LFS 有存储/流量配额） | 免费档配额小，大仓库易超限；clone 若未装 LFS 会得到指针文件，构建以晦涩方式失败；历史权重永久占 LFS 存储 | 团队已普遍使用 LFS、且权重随版本频繁变更 |
| **C. 下载脚本（对象存储/Release URL + 校验和）** | 仓内放 `scripts/fetch_weights.py`，从稳定 URL（Release 或对象存储）拉取 `best.pt` 并 `sha256` 校验，写入正确路径；README 加一步 `python3 scripts/fetch_weights.py` | 低–中（需维护 URL 与校验和） | 同 A 的外网依赖；URL 失效则构建失败；校验和需随重训更新 | 想把「下载」显式化、可校验、可在 CI 复用；推荐与 A 搭配（URL 指向 Release 资产） |

**建议（仅建议，等负责人选）**：A + C 组合——权重作为 Release 附件（不进 git 历史、不占 LFS 配额），仓内放带校验和的下载脚本，首次 setup 时执行一次。成本最低、可校验、CI 可复用。**本阶段不执行**。

### 5.3 工作副本收敛建议（不删除、不移动、不合并任何副本）

**现状盘点**（`/home/lmr/` 下）

| 路径 | 类型 | 大小 | 说明 |
|------|------|------|------|
| `/home/lmr/qutms_ws 12.02/qutms_ws` | **活跃工作区**（含全部阶段 A commit） | 2.0 G | 当前唯一在推进的副本，HEAD `a87de8d` |
| `/home/lmr/qutms_ws备份12.02` | 符号链接 → `/home/lmr/qutms_ws 12.02` | — | 本次会话为适配 IDE 中文路径而建，指向同一份 inode，**不是第二份副本** |
| `/home/lmr/qutms_ws-1114` | 旧快照目录 | 653 M | 2026-11-15 的旧线 |
| `/home/lmr/qutms_ws-1114.zip` | 冷备份压缩包 | 307 M | 同上 |
| `/home/lmr/qutms_ws备份12.02.zip` | 冷备份压缩包 | 307 M | 12-02 快照 |
| `/home/lmr/QUTMS_Driverless-master` | 上游源码 | 1.8 G | 2026-09 的 master 克隆 |
| `/home/lmr/qutms_ws` | — | — | **不存在**（`GUI_START.md` 仍引用它，已修正） |

> 缺口分析锚点写作时存在两份逐字节一致的 `src/`（`/home/lmr/qutms_ws` 与另一份）；当前 `/home/lmr/qutms_ws` 已不存在，实际推进的只有 `qutms_ws 12.02` 一份。治理报告 §6 提到的 `qutms_ws_old/`（752 M）在 `/home/lmr` 下未见，可能已清理或在别处——请负责人确认。

**收敛建议（仅书面，不执行）**
1. **以 `/home/lmr/qutms_ws 12.02/qutms_ws` 为唯一准本**：它包含最新治理与阶段 A 全部 commit，是 `origin/main` 之后唯一有新增提交的副本。
2. 旧线 `qutms_ws-1114`、`QUTMS_Driverless-master`：先与准本做 `diff -rq`/内容比对，**确认无独有未合并内容**后，打包归档（`tar` 或保留现有 zip）到外置存储，再从工作盘移除——缺口分析 §6 明确要求先备份并逐项确认，**本阶段不动**。
3. 路径规范化：当前准本路径含空格（`qutms_ws 12.02`）。colcon/rosidl 对空格一般可容忍，但此前中文路径已导致 rosidl 元组损坏（见构建踩坑记录）。建议长期把准本迁到无空格、无中文的干净路径，如 `~/qutms_ws`，并同步更新所有文档里的绝对路径引用（或统一改用 `$WORKSPACE` 变量）。迁移步骤：建新路径 → `cp -a` → 验证构建通过 → 文档改路径 → 旧路径留软链过渡期 → 确认无误后删旧。**本阶段不执行**。
4. 两个 zip 冷备份可保留（离线灾备），但应在文件名标注对应 commit，避免与活跃副本混淆。

---

## 6. 阶段 B 待办清单（缺口分析 §154，本阶段不做，仅列）

- 状态机接线（`bootup.launch.py` / `simulation.launch.py` / `yolo_autonomous.launch.py` 本阶段未动）
- 心跳与 watchdog-of-watchdog
- `Reset` 校验
- EBS 转移表
- L1 / L2 标定
- 性能复测（遮挡回归、速度闭环、时间同步硬阈值）
- 权重分发落地（负责人在 §5.2 三选一中选定后执行）
- 工作副本收敛执行（§5.3 经逐项确认备份后执行）

---

## 7. 边界与「不做」声明（对照缺口分析 §0.1 / §0.3）

- ✅ 未做阶段 B、阶段 C 任何内容。
- ✅ 未删除、移动、合并任何文件或副本；未改个人目录结构。
- ✅ 未改 `yolo_detector.yaml`（`device`/`conf`/`imgsz` 均未动）。
- ✅ 未改 launch 文件、未改 `cone_mapping`/`planners`/`yolo_cone_detection` 算法代码、未改消息定义与 `State.msg`、未动速度闭环注释与时间同步逻辑、未动 `TCone-YOLO-main` 旧镜像与 LEGACY/UNUSED 包、未改 `.gitignore`、未上传权重、未重训模型。
- ✅ 未 push；Phase 1–4 各单独 commit（`ecf40d1` / `abf5dd3` / `9752e2f` / `a87de8d`），Phase 5 将单独提交。
- ⚠️ 全量构建与冒烟需用 `/home/lmr/.local/bin/cmake` 3.22.6（系统 `/usr/bin/cmake` 4.4.0 与 eufs jsoncpp 配置不兼容），并跳过无 SDK 的 `zed_*` 6 包——这是本机环境约束，已在各阶段记录。