# sim smoke — 2026-12-03-9752e2f

- workspace: `/home/lmr/qutms_ws 12.02/qutms_ws`
- ROS_DOMAIN_ID: 43
- launch cmd: `ros2 launch qutms_eufs_bridge yolo_autonomous_loop.launch.py track:=small_oval gazebo_gui:=false rviz:=false rqt:=false`
- smoke cmd:  `ros2 run system_smoke system_smoke --profile sim --window 15`
- chain ready: yes
- result: 13 PASS / 7 FAIL / 0 SKIP
- exit code: 1

## root-cause notes (auto-scanned from launch.log)
- DETECTOR CRASH: no CUDA GPU on this host; yolo_detector.yaml requests device 'cuda:0' and torch aborts.
  -> Cascade: no /slam/cone_detection -> no /mapping/cone_map -> no /planning/path_with_speeds;
     yolo_detector_node parameter service unreachable. This is an ENVIRONMENT limitation
     (this box has SVGA3D softGL, no nvidia-smi), NOT a regression from stage-A code changes.
     yolo_detector.yaml is outside the stage-A edit boundary, so device is NOT changed here.
- WATCHDOG COLD-START (phase 3a) CONFIRMED LIVE: safety_watchdog commanded stop because no path
  arrived since start (see launch.log). Proves the cold-start blind spot is closed in-chain.

## failed checks
FAIL [liveness] /slam/cone_detection: 0 messages in 15s
FAIL [liveness] /mapping/cone_map: 0 messages in 15s
FAIL [liveness] /planning/path_with_speeds: 0 messages in 15s
FAIL [params  ] expected nodes not running: ['yolo_detector_node']
FAIL [params  ] /yolo_detector_node size_gate: node/param unavailable (parameter service not reachable)
FAIL [params  ] /yolo_detector_node cone_real_height: node/param unavailable (parameter service not reachable)
FAIL [params  ] /yolo_detector_node cone_large_height: node/param unavailable (parameter service not reachable)

## full smoke output
```
[smoke] profile=sim window=15.0s only=['liveness', 'params', 'qos', 'tf'] domain=43
PASS [tf      ] edge track->base_link ok (EUFS gazebo_race_car_plugin publishes track->odom->base_link (pluginParams map/odom/base_frame))
PASS [tf      ] edge base_link->zed2i ok (sim URDF mount via chassis; value source eufs_racecar/urdf/robot.urdf.xacro:103 (-0.370, 0, 0.900); composed over chassis z=wheel_diameter/2, so numeric check skipped in sim)
PASS [tf      ] camera leaf frame 'zed2i_left_camera_frame_optical' resolvable
PASS [tf      ] camera leaf frame 'zed2i_right_camera_frame_optical' resolvable
PASS [liveness] /zed2i/zed_node/rgb/image_rect_color: 61 msgs, frame 'zed2i_depth_camera_frame'
PASS [liveness] /zed2i/zed_node/depth/depth_registered: 62 msgs, frame 'zed2i_depth_camera_frame'
PASS [liveness] /zed2i/zed_node/rgb/camera_info: 105 msgs, frame 'zed2i_depth_camera_frame'
FAIL [liveness] /slam/cone_detection: 0 messages in 15s
FAIL [liveness] /mapping/cone_map: 0 messages in 15s
FAIL [liveness] /planning/path_with_speeds: 0 messages in 15s
PASS [liveness] /control/driving_command: 316 msgs, frame 'base_link'
PASS [qos     ] /slam/cone_detection: no publisher (skip)
PASS [qos     ] /mapping/cone_map: pub={'BEST_EFFORT'} sub={'BEST_EFFORT'} deliverable
PASS [qos     ] /planning/path_with_speeds: pub={'BEST_EFFORT'} sub={'BEST_EFFORT'} deliverable
PASS [qos     ] /control/driving_command: pub={'RELIABLE'} sub={'BEST_EFFORT', 'RELIABLE'} deliverable
FAIL [params  ] expected nodes not running: ['yolo_detector_node']
FAIL [params  ] /yolo_detector_node size_gate: node/param unavailable (parameter service not reachable)
FAIL [params  ] /yolo_detector_node cone_real_height: node/param unavailable (parameter service not reachable)
FAIL [params  ] /yolo_detector_node cone_large_height: node/param unavailable (parameter service not reachable)
PASS [params  ] /path_tracker_node wheelbase = 1.58 (expect 1.58)
SUMMARY: 13 PASS / 7 FAIL / 0 SKIP -> SMOKE FAILED
[ros2run]: Process exited with failure 1
```
