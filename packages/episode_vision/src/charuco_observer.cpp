#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <map>
#include <array>
#include <iostream>
#include <functional>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

using SteadyClock = std::chrono::steady_clock;
namespace fs = std::filesystem;

//原图订阅 -> ChArUco 角点检测/预览；仅在用户调用保存服务时写样本。
//不启动相机、不订阅 YOLO 带框图、不获取机器人位姿，也不发送运动命令。
class CharucoObserver : public rclcpp::Node
{
public:
  //固定参数描述打印板；measured_square_m=0 时允许预览，但禁止保存标定数据。
  CharucoObserver() : Node("charuco_observer")
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    const auto board_file = declare_parameter<std::string>("board_file", "", fixed);
    output_dir_ = declare_parameter<std::string>("output_dir", "", fixed);
    measured_square_ = declare_parameter<double>("measured_square_m", 0., fixed);
    max_age_ = declare_parameter<double>("max_frame_age_s", 1., fixed);
    min_corners_ = declare_parameter<int>("min_corners", 12, fixed);
    const auto topic = declare_parameter<std::string>("image_topic", "camera/color/image_raw", fixed);

    if (!std::isfinite(measured_square_) || measured_square_ < 0. ||
      !std::isfinite(max_age_) || max_age_ < .1 || max_age_ > 5. || topic.empty())
    {
      throw std::invalid_argument("invalid calibration observer parameters");
    }
    cv::FileStorage config(board_file, cv::FileStorage::READ);
    if (!config.isOpened() || std::string(config["schema"]) != "episode_charuco_v1" ||
      std::string(config["dictionary"]) != "DICT_4X4_50")
    {
      throw std::invalid_argument("expected matching charuco_a4.json");
    }
    board_id_ = std::string(config["board_id"]);
    const double square = config["nominal_square_m"], marker = config["nominal_marker_m"];
    const int nx = config["squares_x"], ny = config["squares_y"];
    if (nx < 3 || nx > 10 || ny < 3 || ny > 10 || !std::isfinite(square) ||
      !std::isfinite(marker) || square < .005 || square > .1 || marker <= 0 || marker >= square ||
      board_id_.empty() || min_corners_ < 6 || min_corners_ > (nx-1)*(ny-1) ||
      (measured_square_ > 0. && (measured_square_ < .8*square || measured_square_ > 1.2*square)))
    {
      throw std::invalid_argument("board geometry differs from supplied printable board");
    }
    effective_square_ = measured_square_ > 0. ? measured_square_ : square;
    board_ = cv::aruco::CharucoBoard::create(nx, ny, effective_square_,
      marker * effective_square_ / square,
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));
    //按所选大板/小板配置核对编号与坐标约定；升级 OpenCV 后发现不一致则拒绝，不静默换坐标系。
    const auto ids = config["marker_ids"];
    const auto points = config["corner_points_m"];
    if (ids.size() != board_->ids.size() || points.size() != board_->chessboardCorners.size()) {
      throw std::invalid_argument("board identity mismatch");
    }
    for (std::size_t i = 0; i < board_->ids.size(); ++i) {
      if (int(ids[int(i)]) != board_->ids[i]) {throw std::invalid_argument("marker IDs changed");}
    }
    for (std::size_t i = 0; i < board_->chessboardCorners.size(); ++i) {
      const auto point = points[int(i)];
      const cv::Point3f expected{static_cast<float>(double(point[0]) * effective_square_ / square),
        static_cast<float>(double(point[1]) * effective_square_ / square),
        static_cast<float>(double(point[2]) * effective_square_ / square)};
      if (cv::norm(expected - board_->chessboardCorners[i]) > 1e-6) {
        throw std::invalid_argument("OpenCV board coordinates differ from frozen geometry");
      }
    }
    parameters_ = cv::aruco::DetectorParameters::create();
    parameters_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_NONE;
    preview_ = create_publisher<sensor_msgs::msg::Image>("calibration/image", rclcpp::SensorDataQoS());
    status_ = create_publisher<std_msgs::msg::String>("calibration/status", rclcpp::QoS(1).transient_local());
    subscription_ = create_subscription<sensor_msgs::msg::Image>(topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&CharucoObserver::image_callback, this, std::placeholders::_1));
    //元数据按映射后时间戳关联原始 Windows 时刻，供采样追溯；不改变角点或图像。
    source_info_ = create_subscription<std_msgs::msg::String>("image_source", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & message) {
        try {
          auto value = [&message](const std::string & key) {
              const auto begin = message.data.find(key + "=");
              if (begin == std::string::npos) {throw std::runtime_error("missing clock metadata");}
              return std::stoll(message.data.substr(begin + key.size() + 1));
            };
          if (message.data.find("stamp_semantics=wsl_mapped_") == std::string::npos) {return;}
          clock_metadata_[value("mapped_stamp_ns")] = {value("source_host_read_ns"), value("mapping_rtt_ns")};
          while (clock_metadata_.size() > 64) {clock_metadata_.erase(clock_metadata_.begin());}
        } catch (const std::exception &) {}
      });
    training_service_ = create_service<std_srvs::srv::Trigger>("calibration/save_training_sample",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        save_sample("training", *response);
      });
    validation_service_ = create_service<std_srvs::srv::Trigger>("calibration/save_validation_sample",
      [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr response) {
        save_sample("validation", *response);
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
        if (valid_ && !fresh()) {valid_ = false; report("STALE; no fresh board observation");}
      });
    report("WAITING; preview only until measured_square_m and output_dir are set");
  }

private:
  //来源时间与单调接收时间都必须有效；接受上游明确映射到 WSL 时钟的读帧时间，
  //同时保存原始时钟元数据。不通过跳过时效检查或给旧图盖当前时间来恢复预览。
  bool fresh() const
  {
    if (!valid_) {return false;}
    const double source_age = (now() - rclcpp::Time(header_.stamp)).seconds();
    return source_age >= -.5 && source_age <= max_age_ &&
      std::chrono::duration<double>(SteadyClock::now() - received_).count() <= max_age_;
  }

  void report(const std::string & text)
  {
    std_msgs::msg::String message;
    message.data = "CHARUCO; board=" + board_id_ + "; " + text;
    status_->publish(message);
  }

  //由 ROS 原始 Image 消息触发，直接检测棋盘角点；单线程 executor 串行管理缓存与保存服务。
  void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr message)
  {
    valid_ = false;
    try {
      const double source_age = (now() - rclcpp::Time(message->header.stamp)).seconds();
      if (message->header.frame_id.empty() || message->width == 0 || message->height == 0 ||
        message->width > 1920 || message->height > 1080 || source_age < -.5 || source_age > max_age_)
      {
        throw std::runtime_error("invalid or stale source image");
      }
      if (!fixed_frame_.empty() && (fixed_frame_ != message->header.frame_id ||
        fixed_size_ != cv::Size(int(message->width), int(message->height))))
      {
        throw std::runtime_error("source resolution/frame_id changed; restart with a new dataset");
      }
      raw_ = cv_bridge::toCvCopy(message, "bgr8")->image;
      std::vector<std::vector<cv::Point2f>> markers, rejected;
      std::vector<int> marker_ids;
      cv::aruco::detectMarkers(raw_, board_->dictionary, markers, marker_ids, parameters_, rejected);
      corner_ids_.clear(); corners_.clear();
      if (!marker_ids.empty()) {
        cv::aruco::interpolateCornersCharuco(markers, marker_ids, raw_, board_, corners_, corner_ids_);
      }
      cv::Mat preview = raw_.clone();
      if (!corner_ids_.empty()) {cv::aruco::drawDetectedCornersCharuco(preview, corners_, corner_ids_);}
      preview_->publish(*cv_bridge::CvImage(message->header, "bgr8", preview).toImageMsg());
      if (int(corners_.size()) < min_corners_) {
        report("NO_BOARD_OR_TOO_FEW_CORNERS; corners=" + std::to_string(corners_.size()));
        return;
      }
      std::vector<cv::Point2f> hull;
      cv::convexHull(corners_, hull);
      if (cv::contourArea(hull) < raw_.total() * .01) {
        throw std::runtime_error("board too small or corners nearly collinear");
      }
      header_ = message->header;
      received_ = SteadyClock::now();
      fixed_frame_ = header_.frame_id; fixed_size_ = raw_.size();
      valid_ = true;
      report("DETECTED; corners=" + std::to_string(corners_.size()) + "; not a calibration result");
    } catch (const std::exception & error) {report(std::string("ERROR; ") + error.what());}
  }

  //由用户的 Trigger 请求触发；每次只保存当前一帧的原图与角点，绝不自动连续采集。
  //训练与独立验证目录分开，保存可用的原始时钟/映射信息；服务成功仅表示落盘，
  //不表示标定通过、曝光时间已硬同步或机械臂可运动。
  void save_sample(const std::string & role, std_srvs::srv::Trigger::Response & response)
  {
    try {
      if (output_dir_.empty() || measured_square_ <= 0.) {
        throw std::runtime_error("set output_dir and measured_square_m after measuring the print");
      }
      if (!fresh()) {throw std::runtime_error("no fresh valid board observation");}
      const auto stamp = rclcpp::Time(header_.stamp).nanoseconds();
      if (stamp <= 0 || stamp <= last_saved_stamp_) {
        throw std::runtime_error("same/older source frame cannot be saved twice");
      }
      const fs::path root = fs::absolute(output_dir_);
      fs::create_directories(root / role);
      const fs::path folder = root / role / ("sample_" + std::to_string(stamp));
      if (!fs::create_directory(folder)) {throw std::runtime_error("sample exists; not overwritten");}
      if (!cv::imwrite((folder / "raw.png").string(), raw_)) {throw std::runtime_error("image write failed");}
      cv::FileStorage record((folder / "observation.json").string(), cv::FileStorage::WRITE | cv::FileStorage::FORMAT_JSON);
      if (!record.isOpened()) {throw std::runtime_error("observation write failed");}
      record << "schema" << "episode_board_observation_v1" << "board_id" << board_id_;
      record << "sample_role" << role << "frame_id" << header_.frame_id;
      record << "stamp_sec" << header_.stamp.sec << "stamp_nanosec" << int(header_.stamp.nanosec);
      record << "width" << raw_.cols << "height" << raw_.rows;
      record << "measured_square_m" << effective_square_ << "opencv_version" << CV_VERSION;
      const auto metadata = clock_metadata_.find(stamp);
      record << "source_clock_metadata_available" << int(metadata != clock_metadata_.end());
      if (metadata != clock_metadata_.end()) {
        record << "timestamp_semantics" << "wsl_mapped_windows_host_read_completion_time";
        record << "original_windows_read_ns" << std::to_string(metadata->second[0]);
        record << "clock_mapping_rtt_ns" << std::to_string(metadata->second[1]);
      } else {record << "timestamp_semantics" << "source_header_clock_unspecified";}
      record << "robot_pose_available" << 0 << "corners" << "[";
      for (std::size_t i = 0; i < corners_.size(); ++i) {
        record << "{" << "id" << corner_ids_[i] << "u" << corners_[i].x << "v" << corners_[i].y << "}";
      }
      record << "]"; record.release();
      last_saved_stamp_ = stamp;
      response.success = true; response.message = folder.string();
    } catch (const std::exception & error) {
      response.success = false; response.message = error.what();
    }
  }

  cv::Ptr<cv::aruco::CharucoBoard> board_;
  cv::Ptr<cv::aruco::DetectorParameters> parameters_;
  cv::Mat raw_;
  std::vector<cv::Point2f> corners_;
  std::vector<int> corner_ids_;
  std_msgs::msg::Header header_;
  cv::Size fixed_size_;
  std::string board_id_, output_dir_, fixed_frame_;
  double effective_square_, measured_square_, max_age_;
  int min_corners_;
  bool valid_ = false;
  std::int64_t last_saved_stamp_ = 0;
  std::map<std::int64_t, std::array<std::int64_t, 2>> clock_metadata_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr source_info_;
  SteadyClock::time_point received_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr preview_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr training_service_, validation_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

//与相机节点独立启动；默认单线程执行器，不自动生成内参、TF 或运动目标。
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {rclcpp::spin(std::make_shared<CharucoObserver>());}
  catch (const std::exception & error) {std::cerr << error.what() << std::endl; result = 2;}
  rclcpp::shutdown();
  return result;
}
