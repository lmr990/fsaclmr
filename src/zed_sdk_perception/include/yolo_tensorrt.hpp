// Minimal TensorRT YOLO inference wrapper.
// Loads a pre-built .engine file, runs forward pass on a single BGR frame,
// returns NMS-filtered boxes. Kept deliberately small: UOA-style pipeline.
#pragma once

#include <string>
#include <vector>
#include <opencv2/opencv.hpp>

struct YoloBox {
  float x1, y1, x2, y2;   // pixel coords on the input image
  float prob;             // confidence
  int label;              // class id
};

class YoloTensorRT {
public:
  YoloTensorRT();
  ~YoloTensorRT();

  // Load a TensorRT engine file into GPU memory. Returns 0 on success.
  int init(const std::string& engine_path, int input_width = 640, int input_height = 640);

  // Run inference on a BGR frame. Returns NMS-filtered detections.
  std::vector<YoloBox> run(const cv::Mat& bgr, float conf_threshold, float nms_threshold = 0.4);

  bool ready() const { return ready_; }

private:
  void* runtime_ = nullptr;
  void* engine_ = nullptr;
  void* context_ = nullptr;
  bool ready_ = false;
  int input_w_ = 640;
  int input_h_ = 640;
};
