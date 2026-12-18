// zed_sdk_perception_node
//
// Real-vehicle perception backend. Holds a ZED SDK handle directly and runs
// the whole detection+fuse pipeline on a dedicated bare thread clocked by
// zed.grab() — the ROS executor never touches the inference loop.
//
// Pipeline (per camera frame):
//   1. zed.grab() blocking wait for the next hardware frame (system clock tick)
//   2. YOLO TensorRT inference on the left RGB image
//   3. 2D boxes -> ZED SDK ingestCustomBoxObjects (stereo triangulation + EKF)
//   4. retrieveObjects -> 3D positions + persistent IDs + tracker confidence
//   5. Distance-tiered confidence gate + motion-state filter (anti ghost cone)
//   6. Publish driverless_msgs/ConeDetectionStamped to slam/cone_detection
//
// References: UOA-FSAE/autonomous (MIT), eduardokobata/zed-perception.

#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <thread>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "driverless_msgs/msg/cone.hpp"
#include "driverless_msgs/msg/cone_detection_stamped.hpp"

#include <sl/Camera.hpp>

#include "yolo_tensorrt.hpp"

using driverless_msgs::msg::Cone;
using driverless_msgs::msg::ConeDetectionStamped;

class ZedSdkPerceptionNode : public rclcpp::Node {
public:
  ZedSdkPerceptionNode() : Node("zed_sdk_perception") {
    // ---- parameters ----
    engine_path_    = this->declare_parameter("engine_path", std::string(""));
    publish_topic_   = this->declare_parameter("publish_topic", std::string("slam/cone_detection"));
    frame_id_        = this->declare_parameter("frame_id", std::string("zed_camera_link"));
    yolo_conf_       = this->declare_parameter("yolo_conf_threshold", 0.40);
    blue_class_      = this->declare_parameter("blue_class_id", 0);
    yellow_class_    = this->declare_parameter("yellow_class_id", 4);

    // distance-tiered tracker confidence gate
    conf_near_ = this->declare_parameter("conf_near", 60.0);
    conf_mid_   = this->declare_parameter("conf_mid", 40.0);
    conf_far_   = this->declare_parameter("conf_far", 25.0);
    dist_near_  = this->declare_parameter("dist_near_m", 8.0);
    dist_mid_   = this->declare_parameter("dist_mid_m", 15.0);
    dist_far_   = this->declare_parameter("dist_far_m", 25.0);

    motion_speed_thresh_ = this->declare_parameter("motion_speed_threshold", 0.1);

    // ---- publisher ----
    detection_pub_ = this->create_publisher<ConeDetectionStamped>(publish_topic_, 10);

    // ---- subscribe odom for motion-state filtering ----
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/ground_truth/odom", 10,
      std::bind(&ZedSdkPerceptionNode::odom_cb, this, std::placeholders::_1));

    // ---- open the ZED camera ----
    if (!open_camera()) {
      RCLCPP_FATAL(this->get_logger(), "Failed to open ZED camera. "
                    "This node is the REAL-VEHICLE backend; run the Python "
                    "node_yolo_detector for Gazebo simulation instead.");
      return;
    }

    // ---- load YOLO TensorRT engine ----
    if (!engine_path_.empty()) {
      if (yolo_.init(engine_path_) != 0) {
        RCLCPP_WARN(this->get_logger(), "YOLO engine load failed at %s — "
                    "node will run with empty detections until fixed.",
                    engine_path_.c_str());
      } else {
        RCLCPP_INFO(this->get_logger(), "YOLO TensorRT engine loaded: %s",
                    engine_path_.c_str());
      }
    }

    // ---- launch the bare detection thread ----
    camera_running_ = true;
    detection_thread_ = std::thread(&ZedSdkPerceptionNode::detection_loop, this);

    RCLCPP_INFO(this->get_logger(), "---zed_sdk_perception node initialised---");
  }

  ~ZedSdkPerceptionNode() override {
    camera_running_ = false;
    if (detection_thread_.joinable()) detection_thread_.join();
    zed_.close();
  }

private:
  bool open_camera() {
    sl::InitParameters params;
    params.camera_resolution = sl::RESOLUTION::HD720;
    params.camera_fps = 30;
    params.depth_mode = sl::DEPTH_MODE::QUALITY;
    params.coordinate_units = sl::UNIT::METER;
    params.coordinate_system = sl::COORDINATE_SYSTEM::RIGHT_HOWERED_Y_UP;

    sl::ERROR_CODE err = zed_.open(params);
    if (err != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "zed.open() failed: %s", sl::toString(err).c_str());
      return false;
    }

    // Enable custom-box object detection for 2D->3D fusion.
    sl::ObjectDetectionParameters det_params;
    det_params.detection_model = sl::OBJECT_DETECTION_MODEL::CUSTOM_BOX_OBJECTS;
    det_params.enable_tracking = true;
    err = zed_.enableObjectDetection(det_params);
    if (err != sl::ERROR_CODE::SUCCESS) {
      RCLCPP_ERROR(this->get_logger(), "enableObjectDetection failed: %s",
                   sl::toString(err).c_str());
      return false;
    }
    return true;
  }

  void odom_cb(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mtx_);
    current_speed_ = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
  }

  // ---- the bare detection thread (clocked by zed.grab) ----
  void detection_loop() {
    sl::Mat left_sl;
    sl::Objects objects;
    sl::ObjectDetectionRuntimeParameters rt_params;

    while (camera_running_ && zed_.grab() == sl::ERROR_CODE::SUCCESS) {
      zed_.retrieveImage(left_sl, sl::VIEW::LEFT);

      // 1. YOLO inference (TensorRT)
      cv::Mat left_cv = slMat2cvMat(left_sl);
      auto dets = yolo_.run(left_cv, yolo_conf_);

      // 2. Repackage boxes for ZED SDK
      std::vector<sl::CustomBoxObjectData> boxes;
      for (auto& d : dets) {
        sl::CustomBoxObjectData obj;
        obj.unique_object_id = sl::generate_unique_id();
        obj.probability = d.prob;
        obj.label = d.label;
        obj.bounding_box_2d = {
          sl::uint2(static_cast<unsigned int>(d.x1), static_cast<unsigned int>(d.y1)),
          sl::uint2(static_cast<unsigned int>(d.x2), static_cast<unsigned int>(d.y1)),
          sl::uint2(static_cast<unsigned int>(d.x2), static_cast<unsigned int>(d.y2)),
          sl::uint2(static_cast<unsigned int>(d.x1), static_cast<unsigned int>(d.y2))
        };
        obj.is_grounded = true;
        boxes.push_back(obj);
      }

      // 3. Hand 2D boxes to ZED SDK for stereo triangulation + EKF tracking
      zed_.ingestCustomBoxObjects(boxes);
      zed_.retrieveObjects(objects, rt_params);

      // 4. Build ROS message with distance gate + motion filter
      ConeDetectionStamped msg;
      msg.header.stamp = this->now();
      msg.header.frame_id = frame_id_;

      bool is_moving;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        is_moving = current_speed_ > motion_speed_thresh_;
      }

      for (auto& obj : objects.object_list) {
        // Motion-state filter: when moving, only accept OK-tracked cones.
        // SEARCHING (EKF extrapolation) diverges in turns -> ghost cones.
        if (is_moving) {
          if (obj.tracking_state != sl::OBJECT_TRACKING_STATE::OK) continue;
        } else {
          if (obj.tracking_state == sl::OBJECT_TRACKING_STATE::OFF) continue;
        }

        // 3D position (SDK already returns meters)
        float x = obj.position[0];
        float y = obj.position[1];
        if (!std::isfinite(x) || !std::isfinite(y)) continue;

        // Distance-tiered confidence gate
        float dist = std::hypot(x, y);
        float required_conf;
        if      (dist <= dist_near_) required_conf = conf_near_;
        else if (dist <= dist_mid_)  required_conf = conf_mid_;
        else if (dist <= dist_far_)  required_conf = conf_far_;
        else continue;  // beyond far range: drop

        if (obj.confidence < required_conf) continue;

        // Color classification
        Cone cone;
        cone.location.x = x;
        cone.location.y = y;
        cone.location.z = 0.0;
        if (obj.raw_label == blue_class_)       cone.color = Cone::BLUE;
        else if (obj.raw_label == yellow_class_) cone.color = Cone::YELLOW;
        else                                    cone.color = Cone::ORANGE_BIG;
        msg.cones.push_back(cone);
      }

      detection_pub_->publish(msg);
    }
  }

  // ---- members ----
  sl::Camera zed_;
  YoloTensorRT yolo_;
  std::thread detection_thread_;
  std::atomic<bool> camera_running_{false};
  std::mutex mtx_;
  double current_speed_ = 0.0;

  std::string engine_path_;
  std::string publish_topic_;
  std::string frame_id_;
  float yolo_conf_;
  int blue_class_;
  int yellow_class_;

  double conf_near_, conf_mid_, conf_far_;
  double dist_near_, dist_mid_, dist_far_;
  double motion_speed_thresh_;

  rclcpp::Publisher<ConeDetectionStamped>::SharedPtr detection_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ZedSdkPerceptionNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
