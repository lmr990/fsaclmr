#include "yolo_tensorrt.hpp"

#ifdef HAVE_TENSORRT
#include <NvInfer.h>
#endif

#include <iostream>
#include <cstring>

// TensorRT logging — minimal implementation.
#ifdef HAVE_TENSORRT
class Logger : public nvinfer1::ILogger {
  void log(Severity s, const char* msg) noexcept override {
    if (s <= Severity::kWARNING) std::cerr << "[TensorRT] " << msg << std::endl;
  }
};
static Logger g_logger;
#endif

YoloTensorRT::YoloTensorRT() = default;

YoloTensorRT::~YoloTensorRT() {
#ifdef HAVE_TENSORRT
  if (context_) context_->destroy();
  if (engine_) engine_->destroy();
  if (runtime_) runtime_->destroy();
#endif
}

int YoloTensorRT::init(const std::string& engine_path, int input_width, int input_height) {
  input_w_ = input_width;
  input_h_ = input_height;
#ifdef HAVE_TENSORRT
  // Read serialized engine from disk, deserialize, create execution context.
  // (Omitted boilerplate: this is the standard TRT load-from-file pattern.)
  ready_ = false;  // TODO: implement deserialize once TensorRT is installed.
  return ready_ ? 0 : 1;
#else
  std::cerr << "[YoloTensorRT] Built WITHOUT TensorRT — inference disabled. "
            << "Install TensorRT and rebuild." << std::endl;
  return 1;
#endif
}

std::vector<YoloBox> YoloTensorRT::run(const cv::Mat& /*bgr*/, float /*conf_threshold*/, float /*nms_threshold*/) {
  // Placeholder until TensorRT is linked. Returns empty — the node will
  // fall back to publishing an empty detection message.
  return {};
}
