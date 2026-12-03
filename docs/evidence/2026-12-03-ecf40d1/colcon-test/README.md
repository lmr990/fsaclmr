# colcon test 复跑归档 — 2026-12-03

本目录归档阶段 A（缺口分析）Phase 2 的一次干净 `colcon test` 复跑结果，junit 文件原样保留，作为治理报告测试数字的证据来源。

## 运行元信息

| 项 | 值 |
|---|---|
| 工作区 | `/home/lmr/qutms_ws 12.02/qutms_ws`（用户为规避 rosidl 中文路径元组损坏，已将原含「备份」的目录重命名为纯 ASCII 路径；旧路径以符号链接指回） |
| HEAD | `ecf40d1`（`gap-stage-a: phase1 fix system_smoke package.xml and sim profile msg_type`，父提交为缺口分析基线 `287563a`） |
| 运行命令 | `colcon test --python-testing pytest --packages-skip zed_components zed_debug zed_description zed_msgs zed_ros2 zed_wrapper --event-handlers console_cohesion+` |
| 开始时间 | 2026-12-03T18:30:11+08:00 |
| 结束时间 | 2026-12-03T18:30:19+08:00（耗时 7.22s） |
| 机器 | `lmr-virtual-machine`（取自各 junit `hostname` 属性） |
| ROS 发行版 | ROS 2 Humble（`/opt/ros/humble`），`cmake` 3.22.6（`/home/lmr/.local/bin/cmake`） |
| Python / pytest | Python 3.10.12 / pytest 6.2.5 |

## 关键说明

1. **必须使用 `--python-testing pytest`**：`colcon test` 的默认 python 测试后端是 `setuppy_test`（走 `python setup.py test` → unittest），在本仓库所有 `ament_python` 包上均 `collected 0 items`，会产出全 0 的假象数字。本仓库的测试全部是 pytest 风格，必须显式加 `--python-testing pytest` 才会真正收集并生成 `build/<pkg>/pytest.xml`。治理报告与本归档的数字均以该模式下的 junit 为准。
2. **`zed_*` 6 个包跳过**：本机未安装 ZED SDK（`find_package(ZED)` 找不到 `ZEDConfig.cmake`），这些包无法构建，因此无法测试。它们属于实车 Stereolabs 相机管线，仿真链与 `system_smoke` 均不依赖，不影响阶段 A 结论。其余 33 个可构建包全部参与了本次复跑。
3. **GUI 的 2 failed 为已知预存失败**：`qutms_test_gui` 的 `test_process_manager_pythonpath.py` 中两个断言硬编码了 `/home/lmr/qutms_ws` 路径，与当前工作区路径不符，属缺口分析已记录的 F5 类预存失败。该包在阶段 A 中零文件改动，按 Phase 2 纪律**未顺手修测试**，留待负责人裁决。

## 复跑结果（以 junit 文件为准）

仅 4 个包含 `test/` 目录并收集到真实测试，其余 13 个 `ament_python` 包收集 0 项（无测试）。

| 包 | collected | passed | failed | errors | skipped | junit 路径 |
|---|---|---|---|---|---|---|
| cone_mapping | 33 | 33 | 0 | 0 | 0 | `cone_mapping/pytest.xml` |
| planners | 60 | 60 | 0 | 0 | 0 | `planners/pytest.xml` |
| yolo_cone_detection | 7 | 7 | 0 | 0 | 0 | `yolo_cone_detection/pytest.xml` |
| qutms_test_gui | 3 | 1 | 2 | 0 | 0 | `qutms_test_gui/pytest.xml` |

合计：collected 103，passed 101，failed 2（全部来自 qutms_test_gui 预存失败），errors 0，skipped 0。

控制台完整输出见 `colcon_test_console.log`；结构化摘要见 `junit_summary.json`。

## 与治理报告数字的关系

治理报告 `docs/integration_governance_report.md` §6 给出的「治理后」数字（cone_mapping 33 / yolo 7 / planners 60 / GUI 2 failed+1 passed）与本次 junit 复跑**完全一致**。缺口分析锚点 #7 中提到的「cone_mapping 12 passed」来自 2026-10-30 的陈旧 `log/latest_test`，对应更早的代码状态，已被本次复跑取代——详见治理报告新增的「2026-12 复跑纠正」一节。