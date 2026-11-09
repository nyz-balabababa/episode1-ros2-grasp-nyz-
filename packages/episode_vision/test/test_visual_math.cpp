#include <iostream>

#include "episode_vision/visual_geometry.hpp"
using namespace episode_vision;
void require(bool condition, const char* message)
{
  if (!condition)
  {
    throw std::runtime_error(message);
  }
}
template <class F>
void rejects(F function)
{
  bool rejected = false;
  try
  {
    function();
  }
  catch (const std::exception&)
  {
    rejected = true;
  }
  require(rejected, "expected geometry rejection");
}
int main(int argc, char** argv)
{
  try
  {
    require(argc == 3, "geometry and URDF arguments required");
    VisualGeometry g(argv[1]);
    VisualKinematics k(argv[2], g);
    require(!g.physical_validated && g.origin.find("synthetic") != std::string::npos,
            "teaching provenance");
    auto p = g.pixel_to_base(320, 240);
    require(cv::norm(p - cv::Vec3d(.25, 0, .30)) < 1e-10, "center ray/plane");
    auto target = g.approach(p);
    require(std::abs(target.p.z() - .35) < 1e-10, "tool approach offset");
    auto q = k.ik(target, std::vector<double>(6, 0));
    auto error = KDL::diff(k.fk(q), target);
    require(error.vel.Norm() < .001 && error.rot.Norm() < .01,
            "full pose IK independent FK verification");
    rejects([&] { k.ik(KDL::Frame(KDL::Vector(3, 0, 1)), q); });
    rejects([&] { g.pixel_to_base(-1, 20); });
    rejects([&] { g.pixel_to_base(0, 0); });
    rejects([&] { g.pixel_to_base(std::numeric_limits<double>::quiet_NaN(), 20); });
    g.distortion.at<double>(0) = .1;
    p = g.pixel_to_base(320 + 570 * .1 * 1.005, 240 + 570 * .2 * 1.005);
    require(cv::norm(p - cv::Vec3d(.295, -.09, .30)) < 1e-7,
            "radial undistortion before ray projection");
    g.rotation = cv::Mat::eye(3, 3, CV_64F);
    rejects([&] { g.pixel_to_base(320, 240); });
    g.rotation = (cv::Mat_<double>(3, 3) << 1, 0, 0, 0, -1, 0, 0, 0, -1);
    g.normal = {1, 0, 0};
    g.plane_d = -.3;
    rejects([&] { g.pixel_to_base(320, 240); });
    rejects([] { VisualGeometry::check_rotation(cv::Mat::zeros(3, 3, CV_64F)); });
    std::cout << "PASS visual math: projection, distortion, rigid transforms, full-pose IK/FK, "
                 "unreachable/parallel/behind/outside/nonfinite rejection\n";
    return 0;
  }
  catch (const std::exception& e)
  {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
