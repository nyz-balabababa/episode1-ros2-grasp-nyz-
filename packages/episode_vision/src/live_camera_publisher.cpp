#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#include <cv_bridge/cv_bridge.h>
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

namespace {
using Clock = std::chrono::steady_clock;
struct Frame {
  std::uint32_t width, height;
  std::uint64_t sequence, host_read_ns;
  std::vector<unsigned char> pixels;
};
struct Socket {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  ~Socket() {if (fd >= 0) {close(fd);}}
};

//连接、请求头和整帧共用一个截止时间；不把网络等待放在 ROS 定时器线程内。
void wait_socket(int fd, short events, Clock::time_point deadline)
{
  while (true) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count();
    if (left <= 0) {throw std::runtime_error("camera frame deadline exceeded");}
    pollfd descriptor{fd, events, 0};
    const int result = poll(&descriptor, 1, static_cast<int>(left));
    if (result > 0 && (descriptor.revents & events)) {return;}
    if (result < 0 && errno == EINTR) {continue;}
    throw std::runtime_error("camera bridge unavailable or frame timed out");
  }
}
void receive_exact(int fd, unsigned char * data, std::size_t size, Clock::time_point deadline)
{
  std::size_t offset = 0;
  while (offset < size) {
    wait_socket(fd, POLLIN, deadline);
    const auto count = recv(fd, data + offset, size - offset, 0);
    if (count < 0 && (errno == EINTR || errno == EAGAIN)) {continue;}
    if (count <= 0) {throw std::runtime_error("incomplete camera frame");}
    offset += static_cast<std::size_t>(count);
  }
}
std::uint64_t number(const unsigned char * bytes, std::size_t size)
{
  std::uint64_t value = 0;
  for (std::size_t i = 0; i < size; ++i) {value = (value << 8) | bytes[i];}
  return value;
}

//仅从 WSL 回环彩色桥取一帧：验证协议、长度和尺寸，不接运动服务端或离线素材。
Frame receive_frame(int port, int timeout_ms)
{
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
  Socket connection;
  if (connection.fd < 0 || fcntl(connection.fd, F_SETFL, O_NONBLOCK) < 0) {
    throw std::runtime_error("cannot create camera socket");
  }
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<std::uint16_t>(port));
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (connect(connection.fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
    if (errno != EINPROGRESS) {throw std::runtime_error("cannot connect camera bridge");}
    wait_socket(connection.fd, POLLOUT, deadline);
    int error = 0;
    socklen_t size = sizeof(error);
    if (getsockopt(connection.fd, SOL_SOCKET, SO_ERROR, &error, &size) < 0 || error) {
      throw std::runtime_error("camera bridge connection failed");
    }
  }
  wait_socket(connection.fd, POLLOUT, deadline);
  if (send(connection.fd, "F", 1, MSG_NOSIGNAL) != 1) {throw std::runtime_error("camera request failed");}
  std::array<unsigned char, 32> header{};
  receive_exact(connection.fd, header.data(), header.size(), deadline);
  if (std::string(header.begin(), header.begin() + 4) != "RGB1") {
    throw std::runtime_error("camera source unavailable/stale; no old frame published");
  }
  Frame frame;
  frame.width = number(header.data() + 4, 4);
  frame.height = number(header.data() + 8, 4);
  const auto size = number(header.data() + 12, 4);
  frame.sequence = number(header.data() + 16, 8);
  frame.host_read_ns = number(header.data() + 24, 8);
  if (!frame.width || frame.width > 1920 || !frame.height || frame.height > 1080 ||
    size != static_cast<std::uint64_t>(frame.width) * frame.height * 3 || !frame.sequence ||
    !frame.host_read_ns || frame.host_read_ns / 1000000000ULL > 2147483647ULL)
  {
    throw std::runtime_error("invalid camera frame metadata");
  }
  frame.pixels.resize(size);
  receive_exact(connection.fd, frame.pixels.data(), frame.pixels.size(), deadline);
  return frame;
}
}  // namespace

//D08 真实彩色输入：后台取新帧，ROS 定时器收取并发布 Image；不识别、不录制、不控制机械臂。
class LiveCameraPublisher : public rclcpp::Node
{
public:
  //读取固定参数并注册发布者/定时器；创建节点不等于已成功获取相机图像。
  LiveCameraPublisher() : Node("live_camera_publisher")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    port_ = declare_parameter<int>("bridge_port", 12348, startup);
    timeout_ms_ = declare_parameter<int>("frame_timeout_ms", 800, startup);
    rate_ = declare_parameter<double>("publish_rate_hz", 10., startup);
    stale_s_ = declare_parameter<double>("stale_timeout_s", 1.5, startup);
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_color_optical_frame", startup);
    camera_name_ = declare_parameter<std::string>("camera_name", "Astra Pro HD Camera", startup);
    const auto topic = declare_parameter<std::string>("image_topic", "camera/color/image_raw", startup);
    if (port_ < 1 || port_ > 65535 || timeout_ms_ < 50 || timeout_ms_ > 5000 ||
      !std::isfinite(rate_) || rate_ < .1 || rate_ > 60 || !std::isfinite(stale_s_) ||
      stale_s_ < .1 || stale_s_ > 10 || frame_id_.empty() || camera_name_.empty() || topic.empty())
    {
      throw std::invalid_argument("invalid live camera configuration");
    }
    publisher_ = create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS());
    info_ = create_publisher<std_msgs::msg::String>("image_source", rclcpp::QoS(1).transient_local());
    last_new_frame_ = Clock::now();
    timer_ = create_wall_timer(std::chrono::milliseconds(20), std::bind(&LiveCameraPublisher::timer_callback, this));
    publish_info("WAITING", "waiting for first actual camera frame");
  }
  //后台请求有统一截止时间，等待结束后由 future 析构回收，不留脱离线程。
  ~LiveCameraPublisher() override {if (request_.valid()) {request_.wait();}}

private:
  //来源状态可晚订阅；仅彩色，未发布深度、虚构内参或相机到机械臂 TF。
  void publish_info(const std::string & status, const std::string & detail)
  {
    std_msgs::msg::String message;
    message.data = "LIVE; status=" + status + "; camera=" + camera_name_ +
      "; source=windows_uvc; sequence=" + std::to_string(sequence_) +
      "; published_frames=" + std::to_string(published_) +
      "; stamp_semantics=windows_host_read_completion_time; depth=false; camera_info=false; detail=" + detail;
    info_->publish(message);
    status_ = status;
  }

  //每轮只收取已完成结果；新序号才发布，重复帧不改时间戳，断流停止发图并报告错误/过期。
  void timer_callback()
  {
    const auto now = Clock::now();
    if (request_.valid() && request_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
      try {
        auto frame = request_.get();
        if (frame.sequence < sequence_) {throw std::runtime_error("capture sequence reset; restart this node with bridge");}
        if (frame.sequence > sequence_) {
          cv::Mat pixels(frame.height, frame.width, CV_8UC3, frame.pixels.data());
          std_msgs::msg::Header header;
          header.stamp.sec = static_cast<std::int32_t>(frame.host_read_ns / 1000000000ULL);
          header.stamp.nanosec = static_cast<std::uint32_t>(frame.host_read_ns % 1000000000ULL);
          header.frame_id = frame_id_;
          publisher_->publish(*cv_bridge::CvImage(header, "bgr8", pixels).toImageMsg());
          sequence_ = frame.sequence;
          ++published_;
          last_new_frame_ = now;
          publish_info("STREAMING", std::to_string(frame.width) + "x" + std::to_string(frame.height));
        }
      } catch (const std::exception & error) {
        publish_info("ERROR", error.what());
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", error.what());
      }
    }
    if (std::chrono::duration<double>(now - last_new_frame_).count() > stale_s_ && status_ != "STALE") {
      publish_info("STALE", "no new actual frame; image publication stopped");
    }
    if (!request_.valid() && now >= next_request_) {
      next_request_ = now + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1. / rate_));
      const auto port = port_, timeout = timeout_ms_;
      request_ = std::async(std::launch::async, [port, timeout]() {return receive_frame(port, timeout);});
    }
  }
  int port_, timeout_ms_;
  double rate_, stale_s_;
  std::string frame_id_, camera_name_, status_;
  std::uint64_t sequence_ = 0, published_ = 0;
  Clock::time_point next_request_{}, last_new_frame_{};
  std::future<Frame> request_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_;
  rclcpp::TimerBase::SharedPtr timer_;
};

//真实采集入口与离线回放入口分开；启动错误不自动切换相机、文件或模拟图像。
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {rclcpp::spin(std::make_shared<LiveCameraPublisher>());}
  catch (const std::exception & error) {
    std::cerr << "live camera input failed: " << error.what() << std::endl;
    result = 2;
  }
  rclcpp::shutdown();
  return result;
}
