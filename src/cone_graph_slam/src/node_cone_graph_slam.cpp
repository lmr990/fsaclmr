// Stage 2: g2o graph optimization.
//
// Graph structure:
//   - VertexSE2 (vehicle pose)     : keyed by key-frame index
//   - VertexPointXY (cone landmark) : keyed by cone ID (color + euclidean match)
//   - EdgeSE2                      : odometry between consecutive key-frames
//   - EdgeSE2PointXY               : cone observation (pose -> cone)
//
// Pipeline:
//   1. On /ground_truth/odom: if moved > kf_trans_thresh OR rotated > kf_rot_thresh,
//      push a new VertexSE2 and connect to previous via EdgeSE2.
//   2. On /mapping/cone_map: associate each cone to existing VertexPointXY
//      (color-filtered + mahalanobis < 7.81); create new vertex if no match.
//      Attach EdgeSE2PointXY from latest key-frame pose to the cone vertex.
//   3. Every optimize_every_kf new key-frames: run g2o LM optimization
//      (Huber kernel on observation edges), anchor oldest pose.
//   4. Publish optimized cone positions to /graph/cone_map.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"
#include "driverless_msgs/msg/cone_detection_stamped.hpp"
#include "driverless_msgs/msg/cone.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"

// g2o headers
#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/types/slam2d/types_slam2d.h"
#include "g2o/core/robust_kernel_impl.h"

using std::placeholders::_1;

namespace cone_graph_slam
{

// Color constants from Cone.msg
static constexpr uint8_t COLOR_BLUE = 0;
static constexpr uint8_t COLOR_YELLOW = 4;
static constexpr uint8_t COLOR_ORANGE_BIG = 2;
static constexpr uint8_t COLOR_ORANGE_SMALL = 3;
static constexpr uint8_t COLOR_UNKNOWN = 1;

struct ConeVertexInfo {
  int vertex_id;     // g2o vertex id
  uint8_t color;
  Eigen::Vector2d pos;  // cached world position
  int obs_count;
};

class ConeGraphSlamNode : public rclcpp::Node
{
public:
  explicit ConeGraphSlamNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("cone_graph_slam_node", options)
  {
    // ---- parameters ----
    // P0-#1: subscribe raw YOLO detections (slam/cone_detection) by default.
    // Previously this consumed /mapping/cone_map — the mapper's already
    // weighted-merged output — which stacked two filters and fed g2o smoothed
    // positions as if they were raw observations. The raw topic preserves
    // per-frame measurements for correct SLAM semantics.
    cone_map_topic_ = this->declare_parameter("cone_map_topic", std::string("slam/cone_detection"));
    odom_topic_ = this->declare_parameter("odom_topic", std::string("/ground_truth/odom"));
    // Stage 5: 自己积分 odom（对标 LART graph_slam）。
    //   integrated=false (默认): 消费外部 odom_topic (sim 真值 / SBG EKF)
    //   integrated=true:         订阅 wheel_twist_topic，用 vx+wz 积分 unicycle 模型
    //                           产生 (x,y,theta)，会有积分漂移，SLAM 回环才有东西可矫正
    integrated_odom_ = this->declare_parameter("integrated_odom", false);
    wheel_twist_topic_ = this->declare_parameter("wheel_twist_topic", std::string("/ground_truth/wheel_twist"));
    output_frame_ = this->declare_parameter("output_frame", std::string("track"));
    publish_rate_ = this->declare_parameter("publish_rate", 10.0);

    kf_trans_thresh_ = this->declare_parameter("kf_translation_threshold", 1.0);
    kf_rot_thresh_ = this->declare_parameter("kf_rotation_threshold", 0.26);
    window_size_ = this->declare_parameter("window_size", 30);
    optimize_every_kf_ = this->declare_parameter("optimize_every_kf", 20);

    assoc_mahal_thresh_ = this->declare_parameter("association_mahal_threshold", 7.81);
    assoc_euclid_fallback_ = this->declare_parameter("association_euclid_fallback", 1.5);

    huber_delta_ = this->declare_parameter("huber_delta", 1.0);

    // ---- Stage 3: loop closure parameters ----
    loop_trans_thresh_ = this->declare_parameter("loop_trans_threshold", 3.0);
    loop_min_kf_gap_ = this->declare_parameter("loop_min_kf_gap", 20);
    loop_min_cone_inliers_ = this->declare_parameter("loop_min_cone_inliers", 5);
    loop_info_gain_ = this->declare_parameter("loop_info_gain", 10.0);  // 比 odometry 强 N 倍

    // ---- setup g2o optimizer ----
    setup_optimizer();

    // ---- subscriptions ----
    rclcpp::QoS cone_qos(rclcpp::KeepLast(10));
    cone_qos.best_effort();
    cone_map_sub_ = this->create_subscription<driverless_msgs::msg::ConeDetectionStamped>(
      cone_map_topic_, cone_qos, std::bind(&ConeGraphSlamNode::cone_map_cb, this, _1));

    // P2-#8: odometry must be BEST_EFFORT depth=1 to match the QOS_LATEST
    // subscribers downstream (path_tracker, etc.). Profile 50 (RELIABLE
    // depth 50) caused RELIABLE->BEST_EFFORT mismatch and intermittent drops.
    rclcpp::QoS odom_qos(rclcpp::KeepLast(1));
    odom_qos.best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, odom_qos, std::bind(&ConeGraphSlamNode::odom_cb, this, _1));

    // Stage 5: integrated 模式。
    // 不广播 TF（会跟 Gazebo 真值 TF 打架导致车瞎跑）。
    // 只在 cone_map_cb 内部把锥桶从真值重投影到漂移位姿。
    if (integrated_odom_) {
      wz_bias_ = this->declare_parameter("wz_bias", 0.01);   // rad/s，模拟陀螺仪偏置
      vx_scale_ = this->declare_parameter("vx_scale", 1.0); // 速度比例误差 1.0=无
      wheel_twist_sub_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
        wheel_twist_topic_, odom_qos, std::bind(&ConeGraphSlamNode::wheel_twist_cb, this, _1));
      RCLCPP_INFO(get_logger(),
        "INTEGRATED odom mode: sub=%s wz_bias=%.4frad/s vx_scale=%.3f (no TF broadcast)",
        wheel_twist_topic_.c_str(), wz_bias_, vx_scale_);
    }

    // ---- publishers ----
    // Use BEST_EFFORT QoS to match bev_viz's QOS_LATEST subscriber.
    // RELIABLE publisher + BEST_EFFORT subscriber causes DDS to drop most
    // messages (FastDDS incompatibility), making GRAPH layer disappear.
    rclcpp::QoS graph_qos(rclcpp::KeepLast(1));
    graph_qos.best_effort();
    graph_map_pub_ = this->create_publisher<driverless_msgs::msg::ConeDetectionStamped>(
      "/graph/cone_map", graph_qos);
    graph_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/graph/pose", 10);
    stats_pub_ = this->create_publisher<std_msgs::msg::String>(
      "/graph/stats", 10);
    // Stage 3.6: RViz 可视化（MarkerArray），与 /mapping/cone_map_viz 对比
    graph_viz_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/graph/cone_map_viz", 10);

    // Put timer in its own ReentrantCallbackGroup so it can publish
    // independently of odom_cb / cone_map_cb which may block on graph_mutex_.
    timer_cb_group_ = this->create_callback_group(
      rclcpp::CallbackGroupType::Reentrant);
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(int(1000.0 / publish_rate_)),
      std::bind(&ConeGraphSlamNode::on_timer, this),
      timer_cb_group_);

    RCLCPP_INFO(get_logger(),
      "cone_graph_slam stage-2 up. sub=%s, %s | kf(trans=%.1fm,rot=%.0fdeg) opt_every=%d",
      cone_map_topic_.c_str(), odom_topic_.c_str(),
      kf_trans_thresh_, kf_rot_thresh_ * 180.0 / M_PI, optimize_every_kf_);

    // ---- start async optimization thread ----
    opt_thread_ = std::thread(&ConeGraphSlamNode::optimize_loop, this);
  }

  ~ConeGraphSlamNode()
  {
    shutdown_ = true;
    opt_cv_.notify_one();
    if (opt_thread_.joinable()) opt_thread_.join();
  }

private:
  // ---- g2o setup ----
  void setup_optimizer()
  {
    optimizer_ = std::make_unique<g2o::SparseOptimizer>();
    // Use dynamic-dimension BlockSolverTraits<-1, -1> as in g2o's official
    // tutorial_slam2d example.
    using BlockSolverType = g2o::BlockSolver<g2o::BlockSolverTraits<-1, -1>>;
    using LinearSolverType = g2o::LinearSolverEigen<BlockSolverType::PoseMatrixType>;
    auto linearSolver = std::make_unique<LinearSolverType>();
    // CRITICAL: setBlockOrdering(false) matches the official slam2d tutorial.
    // Without it, the BlockSolver's internal row-block mapping is left uninitialized
    // and buildSystem() crashes in SparseBlockMatrix::clear().
    linearSolver->setBlockOrdering(false);
    auto solver = new g2o::OptimizationAlgorithmLevenberg(
      std::make_unique<BlockSolverType>(std::move(linearSolver)));
    optimizer_->setAlgorithm(solver);
    optimizer_->setVerbose(false);
  }

  // ---- helpers ----
  static double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q)
  {
    // yaw = atan2(2(wz+xy), 1-2(y^2+z^2))
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  // ---- callbacks ----
  void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = msg;

    double x = msg->pose.pose.position.x;
    double y = msg->pose.pose.position.y;
    double theta = yaw_from_quaternion(msg->pose.pose.orientation);

    // integrated 模式下：odom_cb 不再驱动关键帧（由 wheel_twist_cb 积分驱动），
    // 但仍然记录真值位姿，供 cone_map_cb 做"反算车体系 + 漂移位姿重投影"。
    if (integrated_odom_) {
      gt_x_ = x; gt_y_ = y; gt_theta_ = theta;
      gt_pose_set_ = true;
      return;
    }

    maybe_add_keyframe(x, y, theta);
  }

  // Stage 5: 自己积分 odom（对标 LART）
  // 输入: base_link 系下的 (vx, wz)，模拟真实 IMU + 轮速计前端
  void wheel_twist_cb(const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg)
  {
    double vx = msg->twist.twist.linear.x * vx_scale_;
    double wz = msg->twist.twist.angular.z + wz_bias_;  // 加偏置模拟陀螺仪漂移

    rclcpp::Time t = msg->header.stamp;
    if (!last_integrated_time_set_) {
      last_integrated_time_ = t;
      last_integrated_time_set_ = true;
      return;
    }
    double dt = (t - last_integrated_time_).seconds();
    last_integrated_time_ = t;
    if (dt <= 0.0 || dt > 0.1) return;  // 跳过异常 dt

    // unicycle 积分: 用当前 theta 方向积分
    integrated_x_ += vx * cos(integrated_theta_) * dt;
    integrated_y_ += vx * sin(integrated_theta_) * dt;
    integrated_theta_ = wrap_pi(integrated_theta_ + wz * dt);

    // 复用关键帧判断
    maybe_add_keyframe(integrated_x_, integrated_y_, integrated_theta_);
  }

  // 关键帧判断（odom_cb 和 wheel_twist_cb 共用）
  void maybe_add_keyframe(double x, double y, double theta)
  {
    if (!last_kf_pose_set_) {
      add_keyframe(x, y, theta, /*anchor=*/true);
      last_kf_pose_set_ = true;
      return;
    }

    double dx = x - last_kf_x_;
    double dy = y - last_kf_y_;
    double dist = std::hypot(dx, dy);
    double dtheta = wrap_pi(theta - last_kf_theta_);

    if (dist >= kf_trans_thresh_ || std::abs(dtheta) >= kf_rot_thresh_) {
      add_keyframe(x, y, theta, /*anchor=*/false);
    }
  }

  void add_keyframe(double x, double y, double theta, bool anchor)
  {
    std::lock_guard<std::mutex> lk(graph_mutex_);
    auto v = new g2o::VertexSE2();
    v->setId(next_vertex_id_++);
    v->setEstimate(g2o::SE2(x, y, theta));
    v->setFixed(anchor);
    optimizer_->addVertex(v);

    // odometry edge to previous key-frame
    if (last_pose_vertex_ != nullptr) {
      auto e = new g2o::EdgeSE2();
      e->vertices()[0] = last_pose_vertex_;
      e->vertices()[1] = v;
      // measurement: relative motion from previous kf to this one
      double dx = x - last_kf_x_;
      double dy = y - last_kf_y_;
      double dtheta = wrap_pi(theta - last_kf_theta_);
      e->setMeasurement(g2o::SE2(dx, dy, dtheta));
      // info matrix: odometry fairly reliable
      double info = 1.0 / (0.1 * 0.1);
      e->setInformation(Eigen::Matrix3d::Identity() * info);
      optimizer_->addEdge(e);
    }

    last_pose_vertex_ = v;
    last_kf_x_ = x;
    last_kf_y_ = y;
    last_kf_theta_ = theta;
    kf_count_++;

    // 记录关键帧历史（供回环检测用）
    kf_history_.push_back({v, x, y, theta, {}});

    // P1-#2: sliding window — fix old pose vertices beyond window_size.
    // Without this, the graph grows unbounded and every optimize() call
    // solves the full history (O(N) Hessian each time). We anchor the
    // oldest poses as fixed rather than deleting them, preserving graph
    // connectivity and loop-closure references.
    if (window_size_ > 0 && static_cast<int>(kf_history_.size()) > window_size_) {
      int to_fix = static_cast<int>(kf_history_.size()) - window_size_;
      for (int i = 0; i < to_fix; ++i) {
        auto & old_kf = kf_history_[i];
        if (!old_kf.vertex->fixed()) {
          old_kf.vertex->setFixed(true);
        }
      }
      RCLCPP_INFO(get_logger(),
        "sliding window: fixed %d old pose vertices (window=%d, total_kf=%zu)",
        to_fix, window_size_, kf_history_.size());
    }

    // Stage 3: 尝试回环检测
    if (kf_count_ >= loop_min_kf_gap_ + 1) {
      detect_loop(v, x, y, theta);
    }

    // trigger optimization every N key-frames (async: just set flag, thread will pick it up)
    if (kf_count_ > 0 && kf_count_ % optimize_every_kf_ == 0) {
      opt_requested_ = true;
      opt_cv_.notify_one();
    }
  }

  // ---- Stage 3: 回环检测 ----
  struct KeyFrame {
    g2o::VertexSE2* vertex;
    double x, y, theta;
    // P0-#1: cone vertices observed at this key-frame.
    // Used for geometric loop verification (shared-cone inlier count).
    std::vector<int> observed_cone_ids;
  };

  // P0-#1: count shared cone observations between two key-frames.
  static int count_shared_cones(const std::vector<int>& a, const std::vector<int>& b)
  {
    std::unordered_set<int> b_set(b.begin(), b.end());
    int shared = 0;
    for (int id : a) {
      if (b_set.count(id)) shared++;
    }
    return shared;
  }

  void detect_loop(g2o::VertexSE2* current_v, double cx, double cy, double ctheta)
  {
    // 1) 找候选：位姿距离 < loop_trans_thresh_，且 index 差 > loop_min_kf_gap_
    int current_idx = static_cast<int>(kf_history_.size()) - 1;
    int best_candidate = -1;
    int best_shared = 0;
    double best_dist = loop_trans_thresh_;

    for (int i = 0; i < current_idx - loop_min_kf_gap_; ++i) {
      const auto & kf = kf_history_[i];
      double dx = cx - kf.x;
      double dy = cy - kf.y;
      double d = std::hypot(dx, dy);
      if (d < loop_trans_thresh_) {
        // P0-#1: geometric verification — both frames must share observed
        // cones. The old heuristic (cone_index_.size() >= N) fired on any
        // map with enough cones, even on long straights.
        int shared = count_shared_cones(
          kf_history_[current_idx].observed_cone_ids, kf.observed_cone_ids);
        if (shared > best_shared || (shared == best_shared && d < best_dist)) {
          best_shared = shared;
          best_dist = d;
          best_candidate = i;
        }
      }
    }

    // Require enough shared cones to trust the loop.
    if (best_candidate < 0 || best_shared < loop_min_cone_inliers_) return;

    // 2) 加回环边：当前帧 -> 候选帧
    // P0-#1 FIX: old code used loop_info = odom_info * loop_info_gain_
    // (=100 * 10 = 1000), which is 40x stronger than a single cone
    // observation edge (info=25). In integrated-odom mode the loop
    // measurement IS the drifted odom differential, so this high-info
    // edge re-enforced drift instead of correcting it.
    //
    // New: info proportional to shared inliers, capped at 10% of total
    // observation info. The cone observation edges (EdgeSE2PointXY) already
    // carry loop consistency through shared cones; this edge only anchors.
    g2o::VertexSE2* cand_v = kf_history_[best_candidate].vertex;
    double cand_x = kf_history_[best_candidate].x;
    double cand_y = kf_history_[best_candidate].y;
    double cand_theta = kf_history_[best_candidate].theta;

    double dx = cx - cand_x;
    double dy = cy - cand_y;
    double dtheta = wrap_pi(ctheta - cand_theta);

    auto e = new g2o::EdgeSE2();
    e->vertices()[0] = cand_v;
    e->vertices()[1] = current_v;
    e->setMeasurement(g2o::SE2(dx, dy, dtheta));
    // Each shared cone contributes ~1/(0.2^2)=25 info. Loop edge = 10%.
    double loop_info = static_cast<double>(best_shared) / (0.2 * 0.2) * 0.1;
    e->setInformation(Eigen::Matrix3d::Identity() * loop_info);
    auto huber = new g2o::RobustKernelHuber();
    huber->setDelta(huber_delta_);
    e->setRobustKernel(huber);
    optimizer_->addEdge(e);

    loop_count_++;
    RCLCPP_INFO(get_logger(),
      "loop closure #%d: kf[%d] -> kf[%d], dist=%.2fm, shared_cones=%d, loop_count=%d",
      (int)loop_count_, best_candidate, current_idx, best_dist, best_shared, (int)loop_count_);
  }

  void cone_map_cb(const driverless_msgs::msg::ConeDetectionStamped::SharedPtr msg)
  {
    latest_cone_map_ = msg;
    if (last_pose_vertex_ == nullptr) return;  // no key-frame yet

    std::lock_guard<std::mutex> lk(graph_mutex_);
    for (const auto & cone : msg->cones) {
      Eigen::Vector2d world_pos(cone.location.x, cone.location.y);
      uint8_t color = cone.color;

      // Stage 5: integrated 模式下，/mapping/cone_map 的锥桶是用【真值 TF】
      // 转换的（Gazebo 直接给位姿），所以锥桶世界坐标=真值，没漂移。
      // 为了模拟真车行为（锥桶世界坐标跟随漂移位姿偏掉），我们：
      //   1) 用真值位姿把锥桶反算回车体系: body_rel = R(gt_θ)^T · (world_pos - gt_t)
      //   2) 用漂移位姿重投影: drifted_world = R(漂θ) · body_rel + 漂t
      // 这样锥桶顶点初始位置就是偏的（跟真车一致），g2o 回环把它拉回来。
      if (integrated_odom_ && gt_pose_set_) {
        double dx = world_pos.x() - gt_x_;
        double dy = world_pos.y() - gt_y_;
        double cgt = cos(gt_theta_), sgt = sin(gt_theta_);
        // R(gt_θ)^T = R(-gt_θ)
        double body_x = cgt * dx + sgt * dy;
        double body_y = -sgt * dx + cgt * dy;
        // 用漂移位姿重投影
        double cd = cos(integrated_theta_), sd = sin(integrated_theta_);
        world_pos.x() = integrated_x_ + cd * body_x - sd * body_y;
        world_pos.y() = integrated_y_ + sd * body_x + cd * body_y;
      }

      // find matching cone vertex by color + mahalanobis/euclidean
      int match_id = associate_cone(world_pos, color);

      g2o::VertexPointXY * v;
      if (match_id < 0) {
        // create new cone vertex with CONTIGUOUS ids.
        // NOTE: g2o's SparseBlockMatrix uses vertex ids as row indices; gaps like
        // 10000+ cause huge/misaligned row allocation and crash buildSystem().
        v = new g2o::VertexPointXY();
        v->setId(next_vertex_id_++);
        v->setEstimate(world_pos);
        v->setFixed(false);
        // CRITICAL: BlockSolver uses marginalized() to split landmarks from poses
        // when computing the Schur complement. VertexPointXY MUST be marginalized
        // for the pose/landmark block decomposition (Hpp, Hll, Hpl) to be allocated.
        v->setMarginalized(true);
        optimizer_->addVertex(v);
        ConeVertexInfo info;
        info.vertex_id = v->id();
        info.color = color;
        info.pos = world_pos;
        info.obs_count = 1;
        match_id_to_index_[info.vertex_id] = cone_index_.size();
        cone_index_.push_back(info);
        // also add to snapshot so /graph/cone_map publishes immediately (before first optimize)
        {
          std::lock_guard<std::mutex> slk(snapshot_mutex_);
          cone_snapshot_.push_back({world_pos.x(), world_pos.y(), color});
          snapshot_cones_ = cone_snapshot_.size();
        }
      } else {
        v = dynamic_cast<g2o::VertexPointXY *>(optimizer_->vertex(match_id));
        cone_index_[match_id_to_index_[match_id]].obs_count++;
      }

      // observation edge: pose -> cone.
      // g2o EdgeSE2PointXY expects the measurement in the POSE (body) frame:
      //   h(zeta1, zeta2) = R(theta1)^T * (p_cone - t_pose1)
      // Since /mapping/cone_map gives cone positions in world frame, we must
      // convert world_pos into the latest key-frame body frame before setMeasurement.
      auto * pose_v = dynamic_cast<g2o::VertexSE2 *>(last_pose_vertex_);
      const g2o::SE2 & pose_est = pose_v->estimate();
      Eigen::Vector2d rel = pose_est.inverse() * world_pos;  // body-frame cone offset

      auto e = new g2o::EdgeSE2PointXY();
      e->vertices()[0] = last_pose_vertex_;
      e->vertices()[1] = v;
      e->setMeasurement(rel);  // body-frame measurement (correct g2o semantics)
      // info matrix: cone observation ~0.2m sigma
      double info = 1.0 / (0.2 * 0.2);
      e->setInformation(Eigen::Matrix2d::Identity() * info);
      // Huber kernel
      auto huber = new g2o::RobustKernelHuber();
      huber->setDelta(huber_delta_);
      e->setRobustKernel(huber);
      optimizer_->addEdge(e);

      // P0-#1: record this cone observation on the current key-frame so
      // loop closure can verify shared cones between key-frames.
      if (!kf_history_.empty()) {
        auto & kf = kf_history_.back();
        // Avoid duplicate entries for the same cone in one frame.
        bool already = false;
        for (int id : kf.observed_cone_ids) {
          if (id == v->id()) { already = true; break; }
        }
        if (!already) kf.observed_cone_ids.push_back(v->id());
      }
    }
  }

  int associate_cone(const Eigen::Vector2d & world_pos, uint8_t color)
  {
    double best_dist = assoc_euclid_fallback_;
    int best_id = -1;
    for (size_t i = 0; i < cone_index_.size(); ++i) {
      if (cone_index_[i].color != color) continue;
      double d = (cone_index_[i].pos - world_pos).norm();
      if (d < best_dist) {
        best_dist = d;
        best_id = cone_index_[i].vertex_id;
        match_id_to_index_[best_id] = i;
      }
    }
    return best_id;
  }

  void optimize()
  {
    // Need at least 1 pose AND 1 landmark vertex; otherwise the Hessian block
    // matrix (pose-dim 3 x point-dim 2) has no block-column for landmarks and
    // buildSystem() crashes inside SparseBlockMatrix::clear().
    if (optimizer_->vertices().size() < 2) return;
    if (cone_index_.empty()) return;
    optimizer_->initializeOptimization();
    // IMPORTANT: second arg is `online` (not failIfNonPositive).
    // online=true skips buildStructure() inside Levenberg::solve(), leaving
    // _Hpp uninitialized and causing SIGSEGV in buildSystem()->clear().
    // Use online=false so the Hessian block structure is built each time.
    int iterations = optimizer_->optimize(3, /*online=*/false);

    // refresh cached cone positions
    for (auto & info : cone_index_) {
      auto * v = dynamic_cast<g2o::VertexPointXY *>(optimizer_->vertex(info.vertex_id));
      if (v) info.pos = v->estimate();
    }

    // update snapshot for lock-free publishing (timer thread reads snapshot, not cone_index_)
    {
      std::lock_guard<std::mutex> slk(snapshot_mutex_);
      cone_snapshot_.clear();
      cone_snapshot_.reserve(cone_index_.size());
      for (const auto & info : cone_index_) {
        cone_snapshot_.push_back({info.pos.x(), info.pos.y(), info.color});
      }
    }
    snapshot_vertices_ = optimizer_->vertices().size();
    snapshot_edges_ = optimizer_->edges().size();
    snapshot_cones_ = cone_snapshot_.size();

    RCLCPP_INFO(get_logger(),
      "optimize: iters=%d vertices=%zu edges=%zu",
      iterations, optimizer_->vertices().size(), optimizer_->edges().size());
  }

  // ---- async optimization thread ----
  // Waits on condition variable for optimize request, then runs optimize()
  // under graph_mutex_ so concurrent callbacks can still add vertices/edges
  // only when optimize is NOT running (they block briefly if needed).
  void optimize_loop()
  {
    while (!shutdown_) {
      std::unique_lock<std::mutex> lk(opt_mutex_);
      opt_cv_.wait(lk, [this] { return opt_requested_ || shutdown_; });
      if (shutdown_) return;
      opt_requested_ = false;
      lk.unlock();

      {
        std::lock_guard<std::mutex> glk(graph_mutex_);
        optimize();
      }
    }
  }

  void on_timer()
  {
    // publish optimized cone map (read from snapshot, not cone_index_)
    driverless_msgs::msg::ConeDetectionStamped out;
    out.header.stamp = this->now();
    out.header.frame_id = output_frame_;
    {
      std::lock_guard<std::mutex> slk(snapshot_mutex_);
      out.cones.reserve(cone_snapshot_.size());
      for (const auto & cs : cone_snapshot_) {
        driverless_msgs::msg::Cone c;
        c.location.x = cs.x;
        c.location.y = cs.y;
        c.location.z = 0.0;
        c.color = cs.color;
        out.cones.push_back(c);
      }
    }
    graph_map_pub_->publish(out);

    // Stage 3.6: 发布 MarkerArray 供 RViz 对比
    publish_cone_viz(out.header.stamp);

    // publish latest pose
    if (latest_odom_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = latest_odom_->header;
      ps.header.frame_id = output_frame_;
      ps.pose = latest_odom_->pose.pose;
      graph_pose_pub_->publish(ps);
    }

    // stats (atomic reads, no lock)
    std_msgs::msg::String s;
    s.data = "stage=loop poses=" + std::to_string(snapshot_vertices_.load()) +
             " cones=" + std::to_string(snapshot_cones_.load()) +
             " edges=" + std::to_string(snapshot_edges_.load()) +
             " loops=" + std::to_string(loop_count_.load());
    stats_pub_->publish(s);
  }

  // Stage 3.6: 把优化后的锥桶地图转成 MarkerArray（不同颜色区分锥桶类型）
  void publish_cone_viz(const builtin_interfaces::msg::Time & stamp)
  {
    visualization_msgs::msg::MarkerArray arr;
    int id = 0;
    std::lock_guard<std::mutex> slk(snapshot_mutex_);
    for (const auto & cs : cone_snapshot_) {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = output_frame_;
      m.ns = "graph_cone_map";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = cs.x;
      m.pose.position.y = cs.y;
      m.pose.position.z = 0.0;
      m.pose.orientation.w = 1.0;
      m.scale.x = 0.3; m.scale.y = 0.3; m.scale.z = 0.3;

      // 按颜色类型着色：BLUE=蓝、YELLOW=黄、ORANGE_BIG/SMALL=橙、UNKNOWN=灰
      std_msgs::msg::ColorRGBA c;
      c.a = 1.0;
      switch (cs.color) {
        case COLOR_BLUE:        c.r = 0.0; c.g = 0.3; c.b = 1.0; break;
        case COLOR_YELLOW:      c.r = 1.0; c.g = 1.0; c.b = 0.0; break;
        case COLOR_ORANGE_BIG:
        case COLOR_ORANGE_SMALL:c.r = 1.0; c.g = 0.5; c.b = 0.0; break;
        default:                c.r = 0.5; c.g = 0.5; c.b = 0.5; break;
      }
      m.color = c;
      arr.markers.push_back(m);
    }
    graph_viz_pub_->publish(arr);
  }

  static double wrap_pi(double a)
  {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  // ---- params ----
  std::string cone_map_topic_;
  std::string odom_topic_;
  std::string output_frame_;
  double publish_rate_;
  double kf_trans_thresh_;
  double kf_rot_thresh_;
  int window_size_;
  int optimize_every_kf_;
  double assoc_mahal_thresh_;
  double assoc_euclid_fallback_;
  double huber_delta_;

  // ---- Stage 3 loop closure params ----
  double loop_trans_thresh_;
  int loop_min_kf_gap_;
  int loop_min_cone_inliers_;
  double loop_info_gain_;

  // ---- g2o state ----
  std::unique_ptr<g2o::SparseOptimizer> optimizer_;
  int next_vertex_id_ = 0;  // contiguous ids for ALL vertices (poses + landmarks)
  std::atomic<int> kf_count_{0};
  std::atomic<int> loop_count_{0};
  bool last_kf_pose_set_ = false;
  g2o::VertexSE2 * last_pose_vertex_ = nullptr;
  double last_kf_x_ = 0, last_kf_y_ = 0, last_kf_theta_ = 0;
  std::vector<KeyFrame> kf_history_;
  std::vector<ConeVertexInfo> cone_index_;
  std::unordered_map<int, size_t> match_id_to_index_;

  // ---- Stage 5: integrated odom state ----
  bool integrated_odom_ = false;
  std::string wheel_twist_topic_;
  double wz_bias_ = 0.01;    // 模拟陀螺仪偏置 (rad/s)
  double vx_scale_ = 1.0;    // 速度比例误差
  double integrated_x_ = 0, integrated_y_ = 0, integrated_theta_ = 0;
  rclcpp::Time last_integrated_time_;
  bool last_integrated_time_set_ = false;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  // 真值位姿（从 /ground_truth/odom 读，用于反算车体系锥桶位置）
  double gt_x_ = 0, gt_y_ = 0, gt_theta_ = 0;
  bool gt_pose_set_ = false;

  // ---- async optimization thread ----
  std::mutex graph_mutex_;           // protects optimizer_, cone_index_, kf_history_
  std::mutex opt_mutex_;            // serializes request vs. cancel
  std::condition_variable opt_cv_;
  std::atomic<bool> opt_requested_{false};
  std::atomic<bool> shutdown_{false};
  std::thread opt_thread_;

  // ---- snapshot for lock-free publishing ----
  struct ConeSnapshot {
    double x, y;
    uint8_t color;
  };
  std::mutex snapshot_mutex_;
  std::vector<ConeSnapshot> cone_snapshot_;
  std::atomic<size_t> snapshot_vertices_{0};
  std::atomic<size_t> snapshot_edges_{0};
  std::atomic<size_t> snapshot_cones_{0};

  // ---- ROS state ----
  driverless_msgs::msg::ConeDetectionStamped::SharedPtr latest_cone_map_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;

  // ---- pubs/subs/timer ----
  rclcpp::Subscription<driverless_msgs::msg::ConeDetectionStamped>::SharedPtr cone_map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr wheel_twist_sub_;
  rclcpp::Publisher<driverless_msgs::msg::ConeDetectionStamped>::SharedPtr graph_map_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr graph_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stats_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_viz_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
};

}  // namespace cone_graph_slam

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // MultiThreadedExecutor so timer (publishing) and subscription callbacks
  // (cone_map / odom) don't block each other while optimize runs in a
  // separate std::thread.
  rclcpp::executors::MultiThreadedExecutor exec;
  auto node = std::make_shared<cone_graph_slam::ConeGraphSlamNode>();
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
