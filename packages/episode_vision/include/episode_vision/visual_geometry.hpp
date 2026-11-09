#pragma once
#include <urdf/model.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace episode_vision
{
// 配置保存相机内参、T_base_camera、目标平面及工具姿态；模拟与实测使用同一数学路径。
// 教学配置不是手眼实测结果；只有内参、外参、平面、模型及源关节映射全部可信后才能用于真实空间定位。
struct VisualGeometry
{
  cv::Mat K, distortion, rotation, tool_rotation;
  cv::Vec3d translation, normal, lower, upper;
  std::string origin, camera_frame, base_frame, tool_frame;
  int width{}, height{};
  bool physical_validated{};
  double plane_d{}, clearance{};
  std::vector<double> scale, offset;

  static std::vector<double> values(const cv::FileNode& n, std::size_t count = 0)
  {
    std::vector<double> v;
    if (!n.isSeq())
    {
      throw std::invalid_argument("expected numeric array");
    }
    for (const auto& x : n)
    {
      if (!x.isReal() && !x.isInt())
      {
        throw std::invalid_argument("non-numeric geometry");
      }
      const double a = double(x);
      if (!std::isfinite(a))
      {
        throw std::invalid_argument("non-finite geometry");
      }
      v.push_back(a);
    }
    if (count && v.size() != count)
    {
      throw std::invalid_argument("wrong geometry array size");
    }
    return v;
  }
  static cv::Mat matrix(const std::vector<double>& v, int rows, int cols)
  {
    return cv::Mat(rows, cols, CV_64F, const_cast<double*>(v.data())).clone();
  }
  static void check_rotation(const cv::Mat& r)
  {
    if (cv::norm(r.t() * r - cv::Mat::eye(3, 3, CV_64F)) > 1e-6 ||
        std::abs(cv::determinant(r) - 1) > 1e-6)
    {
      throw std::invalid_argument("rotation must be orthonormal with determinant +1");
    }
  }
  // 启动时加载固定配置；绝不因文件损坏而回退到单位矩阵或零内参。
  explicit VisualGeometry(const std::string& path)
  {
    cv::FileStorage f(path, cv::FileStorage::READ);
    if (!f.isOpened() || std::string(f["schema"]) != "episode_visual_guidance_v1" ||
        std::string(f["transform_direction"]) != "T_base_camera" ||
        std::string(f["translation_unit"]) != "m")
    {
      throw std::invalid_argument("invalid visual geometry schema/direction/units");
    }
    origin = std::string(f["origin"]);
    camera_frame = std::string(f["camera_frame_id"]);
    base_frame = std::string(f["base_frame_id"]);
    tool_frame = std::string(f["tool_frame_id"]);
    // OpenCV JSON 布尔节点按整数读取；缺少字段也必须拒绝。
    if (f["physical_validated"].empty())
    {
      throw std::invalid_argument("missing validation provenance");
    }
    physical_validated = int(f["physical_validated"]) != 0;
    width = int(f["image_width"]);
    height = int(f["image_height"]);
    if (origin.empty() || camera_frame.empty() || base_frame.empty() || tool_frame.empty() ||
        width < 1 || width > 1920 || height < 1 || height > 1080)
    {
      throw std::invalid_argument("invalid geometry identity");
    }
    K = matrix(values(f["camera_matrix"], 9), 3, 3);
    if (K.at<double>(0, 0) <= 0 || K.at<double>(1, 1) <= 0 || K.at<double>(0, 2) < 0 ||
        K.at<double>(0, 2) >= width || K.at<double>(1, 2) < 0 || K.at<double>(1, 2) >= height ||
        std::abs(K.at<double>(0, 1)) > 1e-9 || std::abs(K.at<double>(1, 0)) > 1e-9 ||
        std::abs(K.at<double>(2, 0)) > 1e-9 || std::abs(K.at<double>(2, 1)) > 1e-9 ||
        std::abs(K.at<double>(2, 2) - 1) > 1e-9)
    {
      throw std::invalid_argument("invalid camera matrix");
    }
    auto d = values(f["distortion"]);
    if (d.size() != 4 && d.size() != 5 && d.size() != 8 && d.size() != 12 && d.size() != 14)
    {
      throw std::invalid_argument("invalid distortion size");
    }
    distortion = matrix(d, 1, int(d.size()));
    auto t = matrix(values(f["T_base_camera"], 16), 4, 4);
    if (cv::norm(t.row(3) - cv::Mat(cv::Matx14d(0, 0, 0, 1))) > 1e-9)
    {
      throw std::invalid_argument("invalid homogeneous row");
    }
    rotation = t(cv::Rect(0, 0, 3, 3)).clone();
    check_rotation(rotation);
    translation = {t.at<double>(0, 3), t.at<double>(1, 3), t.at<double>(2, 3)};
    tool_rotation = matrix(values(f["tool_rotation_base"], 9), 3, 3);
    check_rotation(tool_rotation);
    auto plane = values(f["target_plane_base"], 4);
    normal = {plane[0], plane[1], plane[2]};
    const double n = cv::norm(normal);
    if (n < 1e-9)
    {
      throw std::invalid_argument("zero plane normal");
    }
    normal /= n;
    plane_d = plane[3] / n;
    clearance = double(f["approach_height_m"]);
    if (!std::isfinite(clearance) || clearance < 0 || clearance > .2 || normal[2] < .5)
    {
      throw std::invalid_argument("invalid upward plane/clearance");
    }
    const auto lo = values(f["workspace_min_m"], 3), hi = values(f["workspace_max_m"], 3);
    for (int i = 0; i < 3; ++i)
    {
      lower[i] = lo[i];
      upper[i] = hi[i];
      if (lo[i] >= hi[i])
      {
        throw std::invalid_argument("invalid workspace");
      }
    }
    scale = values(f["model_from_sdk_scale"], 6);
    offset = values(f["model_from_sdk_offset_rad"], 6);
    for (double x : scale)
    {
      if (std::abs(std::abs(x) - 1) > 1e-9)
      {
        throw std::invalid_argument("mapping scale must be +/-1");
      }
    }
  }
  // 像素去畸变 -> 相机射线 -> 基座射线与已知目标平面相交；不伪造深度传感器读数。
  cv::Vec3d pixel_to_base(double u, double v) const
  {
    if (!std::isfinite(u) || !std::isfinite(v) || u < 0 || v < 0 || u >= width || v >= height)
    {
      throw std::invalid_argument("pixel out of bounds");
    }
    std::vector<cv::Point2d> undistorted;
    cv::undistortPoints(std::vector<cv::Point2d>{{u, v}}, undistorted, K, distortion);
    cv::Vec3d ray_camera(undistorted[0].x, undistorted[0].y, 1.);
    cv::Mat q = rotation * cv::Mat(ray_camera);
    cv::Vec3d ray(q.at<double>(0), q.at<double>(1), q.at<double>(2));
    const double denominator = normal.dot(ray);
    if (std::abs(denominator) < 1e-8)
    {
      throw std::runtime_error("ray parallel to target plane");
    }
    const double distance = -(normal.dot(translation) + plane_d) / denominator;
    if (!std::isfinite(distance) || distance <= 0)
    {
      throw std::runtime_error("plane behind camera");
    }
    const cv::Vec3d point = translation + distance * ray;
    for (int i = 0; i < 3; ++i)
    {
      if (!std::isfinite(point[i]) || point[i] < lower[i] || point[i] > upper[i])
      {
        throw std::runtime_error("target outside configured workspace");
      }
    }
    return point;
  }
  KDL::Frame approach(const cv::Vec3d& point) const
  {
    const auto p = point + clearance * normal;
    for (int i = 0; i < 3; ++i)
    {
      if (p[i] < lower[i] || p[i] > upper[i])
      {
        throw std::runtime_error("approach outside workspace");
      }
    }
    return {KDL::Rotation(tool_rotation.at<double>(0, 0), tool_rotation.at<double>(0, 1),
                          tool_rotation.at<double>(0, 2), tool_rotation.at<double>(1, 0),
                          tool_rotation.at<double>(1, 1), tool_rotation.at<double>(1, 2),
                          tool_rotation.at<double>(2, 0), tool_rotation.at<double>(2, 1),
                          tool_rotation.at<double>(2, 2)),
            KDL::Vector(p[0], p[1], p[2])};
  }
};

// 从所选 URDF 构建真实的 FK/数值 IK 计算；当前默认 URDF 是教学模型，不代表实物。
class VisualKinematics
{
 public:
  KDL::Chain chain;
  std::vector<std::string> names;
  std::vector<double> lower, upper;
  explicit VisualKinematics(const std::string& path, const VisualGeometry& g)
  {
    KDL::Tree tree;
    urdf::Model model;
    if (!model.initFile(path) || !kdl_parser::treeFromFile(path, tree) ||
        !tree.getChain(g.base_frame, g.tool_frame, chain) || chain.getNrOfJoints() != 6)
    {
      throw std::invalid_argument("expected six-joint URDF chain");
    }
    for (const auto& segment : chain.segments)
    {
      if (segment.getJoint().getType() == KDL::Joint::None)
      {
        continue;
      }
      auto j = model.getJoint(segment.getJoint().getName());
      if (!j || !j->limits || j->type != urdf::Joint::REVOLUTE)
      {
        throw std::invalid_argument("bounded revolute joints required");
      }
      names.push_back(j->name);
      lower.push_back(j->limits->lower);
      upper.push_back(j->limits->upper);
    }
  }
  KDL::Frame fk(const std::vector<double>& q) const
  {
    if (q.size() != 6)
    {
      throw std::invalid_argument("six model joints required");
    }
    KDL::JntArray a(6);
    for (int i = 0; i < 6; ++i)
    {
      if (!std::isfinite(q[i]) || q[i] < lower[i] - 1e-8 || q[i] > upper[i] + 1e-8)
      {
        throw std::invalid_argument("model joint limit");
      }
      a(i) = q[i];
    }
    KDL::ChainFkSolverPos_recursive solver(chain);
    KDL::Frame result;
    if (solver.JntToCart(a, result) < 0)
    {
      throw std::runtime_error("FK failed");
    }
    return result;
  }
  // 多种确定性初值求完整六维位姿 IK，选离当前关节最近的有效解；用 FK 独立回验。
  std::vector<double> ik(const KDL::Frame& target, const std::vector<double>& current) const
  {
    fk(current);
    KDL::ChainIkSolverPos_LMA solver(chain, 1e-6, 300, 1e-12);
    std::vector<std::vector<double>> seeds{current};
    for (double a : {-1.5, 0., 1.5})
    {
      for (double b : {-1.5, 1.5})
      {
        for (double c : {-1.5, 1.5})
        {
          seeds.push_back({std::atan2(target.p.y(), target.p.x()), a, b, c, 1.5, 0.});
          seeds.push_back({std::atan2(target.p.y(), target.p.x()), a, b, c, -1.5, 0.});
        }
      }
    }
    double best = std::numeric_limits<double>::infinity();
    std::vector<double> answer;
    for (const auto& seed : seeds)
    {
      KDL::JntArray input(6), output(6);
      for (int i = 0; i < 6; ++i)
      {
        input(i) = seed[i];
      }
      solver.CartToJnt(input, target, output);
      std::vector<double> q(6);
      bool valid = true;
      double cost = 0.;
      for (int i = 0; i < 6; ++i)
      {
        q[i] = std::remainder(output(i), 2 * 3.141592653589793);
        if (!std::isfinite(q[i]) || q[i] < lower[i] || q[i] > upper[i])
        {
          valid = false;
          break;
        }
        cost += (q[i] - current[i]) * (q[i] - current[i]);
      }
      if (!valid)
      {
        continue;
      }
      const auto error = KDL::diff(fk(q), target);
      if (error.vel.Norm() > .001 || error.rot.Norm() > .01)
      {
        continue;
      }
      if (cost < best)
      {
        best = cost;
        answer = q;
      }
    }
    if (answer.empty())
    {
      throw std::runtime_error("no verified IK solution");
    }
    // 这只是关节直线插值的限位/末端高度检查，不宣称避障或动力学轨迹规划。
    double delta = 0;
    for (int i = 0; i < 6; ++i)
    {
      delta = std::max(delta, std::abs(answer[i] - current[i]));
    }
    const int steps = std::max(1, int(std::ceil(delta / .02)));
    for (int n = 0; n <= steps; ++n)
    {
      auto q = current;
      for (int i = 0; i < 6; ++i)
      {
        q[i] += (answer[i] - current[i]) * double(n) / steps;
      }
      if (fk(q).p.z() < .02)
      {
        throw std::runtime_error("interpolated tool below teaching floor");
      }
    }
    return answer;
  }
};
}  // namespace episode_vision
