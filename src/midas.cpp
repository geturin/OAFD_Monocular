// TorchScript MiDaS v2.1 Small. RGB in, raw relative inverse depth out.
#include <ATen/Parallel.h>
#include <torch/cuda.h>
#include <torch/script.h>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <std_msgs/UInt64.h>

#include <chrono>

class Midas {
 public:
  explicit Midas(ros::NodeHandle& nh) {
    const auto device = nh.param<std::string>("device", "auto");
    if (device != "auto" && device != "cuda" && device != "cpu")
      throw std::invalid_argument("device must be auto, cuda or cpu");
    if (device == "cuda" && !torch::cuda::is_available())
      throw std::runtime_error("CUDA requested but unavailable. Check TORCH_BUILD and GPU access.");
    if (device != "cpu" && torch::cuda::is_available()) device_ = torch::kCUDA;
    at::set_num_interop_threads(1);
    at::set_num_threads(std::max(1, nh.param("threads", 2)));
    cv::setNumThreads(1);
    module_ = torch::jit::load(nh.param<std::string>("model", OAFD_MODEL), device_);
    module_.eval();
    module_ = torch::jit::freeze(module_);
    c10::InferenceMode guard;
    // Normalize RGB on the inference device. Only transfer a 256x256 input and output.
    mean_ = torch::tensor({0.485f, 0.456f, 0.406f}).to(device_) * 255.f;
    inv_std_ = 1.f / (torch::tensor({0.229f, 0.224f, 0.225f}).to(device_) * 255.f);
    cv::Mat warmup(256, 256, CV_8UC3, cv::Scalar::all(127));
    for (int i = 0; i < 3; ++i) infer(warmup);

    pub_ = nh.advertise<sensor_msgs::Image>("/camera/depth", 1);
    timing_ = nh.advertise<std_msgs::Float64>("inference_ms", 1);
    dropped_ = nh.advertise<std_msgs::UInt64>("skipped_frames", 1);
    ready_ = nh.advertise<std_msgs::Bool>("ready", 1, true);
    sub_ = nh.subscribe("/camera/image_raw", 1, &Midas::image, this,
                        ros::TransportHints().tcpNoDelay());
    std_msgs::Bool ready;
    ready.data = true;
    ready_.publish(ready);
    ROS_INFO_STREAM("MiDaS Small warmed up on " << device_ << ", " << at::get_num_threads()
                    << " CPU threads");
  }

 private:
  torch::Tensor infer(const cv::Mat& rgb) {
    auto input = torch::from_blob(rgb.data, {1, 256, 256, 3}, torch::kUInt8)
                     .to(device_, torch::kFloat32);
    input.sub_(mean_).mul_(inv_std_);
    // Keep channels-last storage. The view has NCHW shape without an RGB copy.
    auto prediction = module_.forward({input.permute({0, 3, 1, 2})}).toTensor();
    return prediction.to(torch::kCPU, torch::kFloat32).contiguous().view({256, 256});
  }

  void image(const sensor_msgs::ImageConstPtr& msg) {
    c10::InferenceMode guard;
    const auto start = std::chrono::steady_clock::now();
    const auto input = cv_bridge::toCvShare(msg, "rgb8");
    cv::Mat resized, depth;
    cv::resize(input->image, resized, cv::Size(256, 256), 0, 0, cv::INTER_LINEAR);
    auto prediction = infer(resized);
    cv::Mat relative(256, 256, CV_32FC1, prediction.data_ptr<float>());
    cv::resize(relative, depth, input->image.size(), 0, 0, cv::INTER_LINEAR);
    // Deliberately avoid per-frame min/max scaling before inverse-depth fitting.
    pub_.publish(cv_bridge::CvImage(msg->header, "32FC1", depth).toImageMsg());
    std_msgs::Float64 time;
    time.data = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - start).count();
    timing_.publish(time);
    if (have_seq_ && msg->header.seq > seq_) skipped_.data += msg->header.seq - seq_ - 1;
    dropped_.publish(skipped_);
    seq_ = msg->header.seq;
    have_seq_ = true;
  }

  torch::Device device_{torch::kCPU};
  torch::jit::Module module_;
  torch::Tensor mean_, inv_std_;
  ros::Publisher pub_, timing_, dropped_, ready_;
  ros::Subscriber sub_;
  uint32_t seq_ = 0;
  bool have_seq_ = false;
  std_msgs::UInt64 skipped_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "midas");
  ros::NodeHandle nh("~");
  try {
    Midas midas(nh);
    ros::spin();
  } catch (const std::exception& e) {
    ROS_FATAL_STREAM("MiDaS: " << e.what());
    return 1;
  }
}
