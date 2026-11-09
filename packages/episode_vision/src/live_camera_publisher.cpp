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
  std::uint64_t host_now_ns = 0, image_stamp_ns = 0, mapping_rtt_ns = 0;
  std::vector<unsigned char> pixels;
};

struct Socket {
  //这里定义了使用TCP连接
  //(AF_INET:使用 IPv4;SOCK_STREAM:使用流式 socket;0:选择该地址族和类型的默认协议；这里就是 TCP)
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

//TCP 提供的是连续字节流，不保证一次 recv() 就收到完整的一帧或完整帧头
//该函数就是收到合计size个字节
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

//仅从 WSL 回环桥取帧；RGB2 保留 Windows 原始读帧时刻，并用本次往返区间显式转换时钟域。
//RGB1 兼容旧测试协议。映射不代表曝光同步；耗时过大、源帧过旧或本地时钟跳变时拒绝。
Frame receive_frame(int port, int timeout_ms)
{
  const auto wall_begin = std::chrono::system_clock::now();
  const auto steady_begin = Clock::now();
  //给整次取图设置截止时间
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
  //创建socket对象，socket：程序使用网络通信的一个端点，准备连接地址
  Socket connection;
  if (connection.fd < 0 || fcntl(connection.fd, F_SETFL, O_NONBLOCK) < 0) {
    throw std::runtime_error("cannot create camera socket");
  }
  //创建描述socket地址的结构体对象
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(static_cast<std::uint16_t>(port));
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

  //connect():连接socket，成功返回0，失败返回-1。建立 TCP 连接
  if (connect(connection.fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
    if (errno != EINPROGRESS) {throw std::runtime_error("cannot connect camera bridge");}
    //等待连接状态发生变化
    wait_socket(connection.fd, POLLOUT, deadline);
    int error = 0;
    socklen_t size = sizeof(error);
    if (getsockopt(connection.fd, SOL_SOCKET, SO_ERROR, &error, &size) < 0 || error) {
      throw std::runtime_error("camera bridge connection failed");
    }
  }
  wait_socket(connection.fd, POLLOUT, deadline);
  if (send(connection.fd, "F", 1, MSG_NOSIGNAL) != 1) {throw std::runtime_error("camera request failed");
  }
  std::array<unsigned char, 32> header{};
  //先收32字节的初始信息：得到宽、高、像素数据长度、帧序号和时间戳
  receive_exact(connection.fd, header.data(), header.size(), deadline);
  const std::string protocol(header.begin(), header.begin() + 4);
  if (protocol != "RGB1" && protocol != "RGB2") {
    throw std::runtime_error("camera source unavailable/stale; no old frame published");
  }

  Frame frame;
  frame.width = number(header.data() + 4, 4);
  frame.height = number(header.data() + 8, 4);
  const auto size = number(header.data() + 12, 4);
  frame.sequence = number(header.data() + 16, 8);
  frame.host_read_ns = number(header.data() + 24, 8);
  if (protocol == "RGB2") {
    std::array<unsigned char, 8> clock_sample{};
    receive_exact(connection.fd, clock_sample.data(), clock_sample.size(), deadline);
    frame.host_now_ns = number(clock_sample.data(), clock_sample.size());
  }

  if (!frame.width || frame.width > 1920 || !frame.height || frame.height > 1080 ||
    size != static_cast<std::uint64_t>(frame.width) * frame.height * 3 || !frame.sequence ||
    !frame.host_read_ns || frame.host_read_ns / 1000000000ULL > 2147483647ULL)
  {
    throw std::runtime_error("invalid camera frame metadata");
  }

  //分配像素空间
  frame.pixels.resize(size);
  //收完整的图像数据
  receive_exact(connection.fd, frame.pixels.data(), frame.pixels.size(), deadline);
  frame.image_stamp_ns = frame.host_read_ns;
  if (protocol == "RGB2") {
    const auto wall_end = std::chrono::system_clock::now();
    const auto wall_elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(wall_end - wall_begin).count();
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - steady_begin).count();
    if (frame.host_now_ns < frame.host_read_ns || frame.host_now_ns - frame.host_read_ns > 500000000ULL ||
      elapsed <= 0 || elapsed > 200000000 || std::abs(wall_elapsed - elapsed) > 25000000)
    {
      throw std::runtime_error("camera clock mapping uncertain, source older than 500ms, or local clock jumped");
    }
    const auto midpoint = std::chrono::duration_cast<std::chrono::nanoseconds>(
      wall_begin.time_since_epoch()).count() + wall_elapsed / 2;
    frame.image_stamp_ns = midpoint - static_cast<std::int64_t>(frame.host_now_ns - frame.host_read_ns);
    frame.mapping_rtt_ns = elapsed;
  }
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
    publisher_ = create_publisher<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS().keep_last(1));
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
      "; stamp_semantics=" + (clock_mapped_ ? std::string("wsl_mapped_windows_host_read_completion_time") :
      std::string("windows_host_read_completion_time")) +
      "; source_host_read_ns=" + std::to_string(host_read_ns_) +
      "; mapped_stamp_ns=" + std::to_string(image_stamp_ns_) +
      "; mapping_rtt_ns=" + std::to_string(mapping_rtt_ns_) +
      "; depth=false; camera_info=false; detail=" + detail;
    info_->publish(message);
    status_ = status;
  }

  //每轮只收取已完成结果；新桥序号才发布，重复帧不刷新时间戳。
  //RGB2 的图像时间是显式换算后的读帧时刻，原始 Windows 时刻与映射 RTT 在 image_source 保留。
  //断流、时钟跳变或映射不确定时停止发布对应图像，不用当前时间覆盖旧帧。
  void timer_callback()
  {
    const auto now = Clock::now();
    if (request_.valid() && request_.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
      try {
        auto frame = request_.get();
        if (frame.sequence < sequence_) {throw std::runtime_error("capture sequence reset; restart this node with bridge");}
        if (frame.sequence > sequence_) {

          //创建图像矩阵对象，引用刚收到的像素数据
          cv::Mat pixels(frame.height, frame.width, CV_8UC3, frame.pixels.data());

          //创建一个存信息的结构体对象
          std_msgs::msg::Header header;
          header.stamp.sec = static_cast<std::int32_t>(frame.image_stamp_ns / 1000000000ULL);
          header.stamp.nanosec = static_cast<std::uint32_t>(frame.image_stamp_ns % 1000000000ULL);
          header.frame_id = frame_id_;

          //向image_topic话题发布图片信息
          publisher_->publish(*cv_bridge::CvImage(header, "bgr8", pixels).toImageMsg());
          sequence_ = frame.sequence;
          host_read_ns_ = frame.host_read_ns; image_stamp_ns_ = frame.image_stamp_ns;
          mapping_rtt_ns_ = frame.mapping_rtt_ns; clock_mapped_ = frame.host_now_ns != 0;
          ++published_;
          //记录“最近一次收到并发布新帧”的时刻
          last_new_frame_ = now;
          //向image_source话题发布图片来源状态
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
    /*
    后台任务正在执行，或已完成但还没收取结果：`valid()` 为 true。
    前面调用 request_.get() 收取结果后：`valid()` 变为 false。
    */
    if (!request_.valid() && now >= next_request_) {
      next_request_ = now + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1. / rate_));
      const auto port = port_, timeout = timeout_ms_;
      //开新的后台线程从wsl取新的图像
      request_ = std::async(std::launch::async, [port, timeout]() {return receive_frame(port, timeout);});
    }
  }


  int port_, timeout_ms_;
  double rate_, stale_s_;
  std::string frame_id_, camera_name_, status_;
  std::uint64_t sequence_ = 0, published_ = 0;
  std::uint64_t host_read_ns_ = 0, image_stamp_ns_ = 0, mapping_rtt_ns_ = 0;
  bool clock_mapped_ = false;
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
