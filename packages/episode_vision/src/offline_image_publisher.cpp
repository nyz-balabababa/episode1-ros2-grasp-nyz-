#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"

//D08 离线输入节点：图片/视频文件 → BGR 图像 → ROS Image；不连接摄像头或机械臂。
class OfflineImagePublisher : public rclcpp::Node
{
public:
  //启动时读取固定参数、打开文件，然后注册定时器；构造函数不执行识别或运动。
  OfflineImagePublisher() : Node("offline_image_publisher")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    const auto input = declare_parameter<std::string>("input_path", "", startup);
    source_type_ = declare_parameter<std::string>("source_type", "image", startup);
    rate_hz_ = declare_parameter<double>("publish_rate_hz", 5.0, startup);
    loop_ = declare_parameter<bool>("loop", false, startup);
    frame_id_ = declare_parameter<std::string>("frame_id", "offline_camera_optical_frame", startup);
    const auto topic = declare_parameter<std::string>("image_topic", "camera/color/image_raw", startup);

    if (input.empty() || !std::filesystem::is_regular_file(input)) {
      throw std::invalid_argument("input_path must name an existing local image/video file");
    }

    input_path_ = std::filesystem::canonical(input).string();

    if (source_type_ != "image" && source_type_ != "video") {
      throw std::invalid_argument("source_type must be image or video");
    }
    if (!std::isfinite(rate_hz_) || rate_hz_ < 0.1 || rate_hz_ > 60.0) {
      throw std::invalid_argument("publish_rate_hz must be finite and in [0.1, 60]");
    }
    if (frame_id_.empty() || topic.empty()) {
      throw std::invalid_argument("frame_id and image_topic must be nonempty");
    }
    //加载图片或视频，失败就报错
    open_source();

    //图像使用传感器 QoS；D09 订阅端也需要使用匹配的 best_effort 配置。
    publisher_ = create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS());
    //来源说明与 END/ERROR 状态保留一条，便于稍后加入的订阅者查看离线边界。
    info_publisher_ = create_publisher<std_msgs::msg::String>(
      "image_source", rclcpp::QoS(1).transient_local());

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz_));

    timer_ = create_wall_timer(period, std::bind(&OfflineImagePublisher::timer_callback, this));

    publish_source_info("READY", "local file opened; waiting for first timer tick");
    RCLCPP_INFO(get_logger(), "OFFLINE %s: %s; requested playback rate %.1f Hz; no depth or calibration",
      source_type_.c_str(), input_path_.c_str(), rate_hz_);
  }

  //节点销毁时释放本地视频文件；没有后台线程、摄像头或 SDK 请求需要清理。
  ~OfflineImagePublisher() override
  {
    video_.release();
  }

private:
  //图片加载一次；视频先验证能读取第一帧。这里仅接受本地普通文件，不打开设备编号或网络流。
  void open_source()
  {
    if (source_type_ == "image") {
      //把图片加载到内存里
      image_ = cv::imread(input_path_, cv::IMREAD_COLOR);
      if (image_.empty()) {throw std::runtime_error("cannot decode input image");}
    } else {
      if (!video_.open(input_path_) || !video_.read(first_video_frame_) || first_video_frame_.empty()) {
        throw std::runtime_error("cannot open/decode first video frame");
      }
    }
  }

  //记录来源与发布计数。时间戳表示回放发布时刻，不冒充原视频/照片的真实拍摄时刻。
  void publish_source_info(const std::string & status, const std::string & detail)
  {
    std::ostringstream description;
    description << "OFFLINE; status=" << status << "; source_type=" << source_type_
      << "; input_path=" << input_path_ << "; published_frames=" << published_frames_
      << "; loop_count=" << loop_count_ << "; frame_id=" << frame_id_
      << "; stamp_semantics=playback_publication_time; depth=false; camera_info=false; detail=" << detail;
    std_msgs::msg::String message;
    message.data = description.str();
    info_publisher_->publish(message);
  }

  //停止的是图像回放定时器；保留节点供查看最终来源状态，不表示机器人任务的结束。
  void stop_playback(const std::string & status, const std::string & reason)
  {
    timer_->cancel();
    video_.release();
    publish_source_info(status, reason);
    RCLCPP_INFO(get_logger(), "%s: %s", status.c_str(), reason.c_str());
  }

  //定时器触发：取一帧 → 填消息 → 发布。图片重复回放；loop 只决定视频读到结尾后是否重开。
  void timer_callback()
  {
    try {
      cv::Mat frame;
      //处理图片情况
      if (source_type_ == "image") {
        frame = image_;
      }
      //处理视频情况
      else if (!first_video_frame_.empty()) {
        frame = first_video_frame_;
        first_video_frame_.release();
      }
      else if (!video_.read(frame) || frame.empty()) {
        if (!loop_) {
          //OpenCV read=false 不一定能区分正常 EOF 和中途解码失败，因此只声明回放读到结束。
          stop_playback("END", "video EOF or decoder returned no frame; no further images published");
          return;
        }
        video_.release();
        if (!video_.open(input_path_) || !video_.read(frame) || frame.empty()) {
          stop_playback("ERROR", "cannot restart video playback");
          return;
        }
        ++loop_count_;
      }

      std_msgs::msg::Header header;
      header.stamp = now(); //离线回放发布时刻；不宣称是设备采样时刻。
      header.frame_id = frame_id_; //只有坐标系名称，没有创建或标定任何 TF。
      auto message = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
      publisher_->publish(*message);
      ++published_frames_; //已发送的图片数量
      publish_source_info("PLAYING", "offline playback frame; image input only");
    } catch (const std::exception & error) {
      stop_playback("ERROR", error.what());
    }
  }

  std::string input_path_, source_type_, frame_id_;
  double rate_hz_ = 5.0;
  bool loop_ = false;
  std::uint64_t published_frames_ = 0, loop_count_ = 0;
  cv::Mat image_, first_video_frame_;
  cv::VideoCapture video_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

//程序入口：创建节点并由默认执行器调度；启动错误直接退出，不自动换成其他数据源。
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<OfflineImagePublisher>());
  } catch (const std::exception & error) {
    std::cerr << "offline image input failed: " << error.what() << std::endl;
    code = 2;
  }
  rclcpp::shutdown();
  return code;
}
