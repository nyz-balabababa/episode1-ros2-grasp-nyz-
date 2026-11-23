#include <nlohmann/json.hpp>
#include "execution.hpp"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <random>
#include <stdexcept>

namespace episode_vla {
namespace {

class EglContext {
public:
  EglContext()
  {
    auto query = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
    auto platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
      eglGetProcAddress("eglGetPlatformDisplayEXT"));
    if (!query || !platform) {
      throw std::runtime_error("EGL device extensions are required for headless rendering");
    }
    std::array<EGLDeviceEXT, 32> devices{};
    EGLint count = 0;
    if (!query(devices.size(), devices.data(), &count) || count == 0) {
      throw std::runtime_error("No EGL devices found");
    }
    const char * configured = std::getenv("MUJOCO_EGL_DEVICE_ID");
    const int first = configured ? std::stoi(configured) : 0;
    if (first < 0 || first >= count) {
      throw std::runtime_error("MUJOCO_EGL_DEVICE_ID is out of range");
    }
    const int last = configured ? first + 1 : count;
    const EGLint attributes[] = {
      EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8,
      EGL_ALPHA_SIZE, 8, EGL_DEPTH_SIZE, 24, EGL_STENCIL_SIZE, 8,
      EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE
    };
    for (int index = first; index < last; ++index) {
      display_ = platform(EGL_PLATFORM_DEVICE_EXT, devices[index], nullptr);
      if (display_ == EGL_NO_DISPLAY || !eglInitialize(display_, nullptr, nullptr)) {
        continue;
      }
      EGLConfig config;
      EGLint matches = 0;
      if (eglChooseConfig(display_, attributes, &config, 1, &matches) && matches &&
        eglBindAPI(EGL_OPENGL_API))
      {
        context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, nullptr);
        if (context_ != EGL_NO_CONTEXT &&
          eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_))
        {
          return;
        }
      }
      release();
    }
    throw std::runtime_error("Could not create a headless OpenGL context on an EGL device");
  }

  ~EglContext() {release();}

private:
  void release()
  {
    if (display_ == EGL_NO_DISPLAY) {return;}
    if (context_ != EGL_NO_CONTEXT) {
      eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
      eglDestroyContext(display_, context_);
    }
    eglTerminate(display_);
    eglReleaseThread();
    display_ = EGL_NO_DISPLAY;
    context_ = EGL_NO_CONTEXT;
  }

  EGLDisplay display_ = EGL_NO_DISPLAY;
  EGLContext context_ = EGL_NO_CONTEXT;
};

int required_id(const mjModel * model, int type, const char * name)
{
  const int id = mj_name2id(model, type, name);
  if (id < 0) {throw std::runtime_error(std::string("Scene is missing ") + name);}
  return id;
}

// The fixed starting pose used in the original demonstration and policy rollouts.
// Storing it as joint targets avoids running a second IK solver during reset.
constexpr Action initial_pose{
  -.34876442346698394, -.0954594510070384, .5151228404674053,
  -.0000027392318447, 1.1511366097435476, -.34876515934436964, 1.
};

}  // namespace

struct Simulation::Impl {
  explicit Impl(const std::string & path)
  {
    char error[1024]{};
    model.reset(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
    if (!model) {throw std::runtime_error(std::string("Cannot load scene: ") + error);}
    data.reset(mj_makeData(model.get()));
    if (!data) {throw std::runtime_error("Cannot allocate MuJoCo data");}
    const auto * m = model.get();
    if (m->nu != 8 || !std::isfinite(m->opt.timestep) || m->opt.timestep <= 0.) {
      throw std::runtime_error("Expected eight actuators and a valid Episode1 timestep");
    }
    const std::array<std::string, 8> joints{
      "joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "left_slide", "right_slide"
    };
    for (int i = 0; i < 8; ++i) {
      const int j = required_id(m, mjOBJ_JOINT, joints[i].c_str());
      const int type = i < 6 ? mjJNT_HINGE : mjJNT_SLIDE;
      if (m->jnt_type[j] != type || m->actuator_trntype[i] != mjTRN_JOINT ||
        m->actuator_trnid[2 * i] != j)
      {
        throw std::runtime_error("Episode1 joint/actuator order does not match the action schema");
      }
      qpos[i] = m->jnt_qposadr[j];
      if (i < 6) {
        lower[i] = m->jnt_range[2 * j];
        upper[i] = m->jnt_range[2 * j + 1];
      }
    }
    lower[6] = 0.;
    upper[6] = 1.;
    const int object = required_id(m, mjOBJ_BODY, "object");
    const int joint = m->body_jntadr[object];
    if (joint < 0 || m->jnt_type[joint] != mjJNT_FREE) {
      throw std::runtime_error("Object must have a free joint");
    }
    object_qpos = m->jnt_qposadr[joint];
    object_id = object;
    tcp = required_id(m, mjOBJ_SITE, "tcp");
    object_geom = required_id(m, mjOBJ_GEOM, "object_geom");
    blue_id = mj_name2id(m, mjOBJ_BODY, "blue_object");
    if (blue_id >= 0) {
      const int blue_joint = m->body_jntadr[blue_id];
      if (blue_joint < 0 || m->jnt_type[blue_joint] != mjJNT_FREE) {
        throw std::runtime_error("Blue cube must have a free joint");
      }
      blue_qpos = m->jnt_qposadr[blue_joint];
      blue_geom = required_id(m, mjOBJ_GEOM, "blue_object_geom");
    }
    evaluation_object_id = object_id;
    evaluation_geom = object_geom;
    left = required_id(m, mjOBJ_GEOM, "left_pad");
    right = required_id(m, mjOBJ_GEOM, "right_pad");
    cameras = {required_id(m, mjOBJ_CAMERA, "front"), required_id(m, mjOBJ_CAMERA, "wrist")};
    const double steps = 1. / (fps * m->opt.timestep);
    if (steps > 1000.) {throw std::runtime_error("Unsupported simulation timestep");}
    substeps = std::max(1, static_cast<int>(std::lround(steps)));
    model->opt.timestep = 1. / (fps * substeps);
    if (m->vis.global.offwidth < image_size || m->vis.global.offheight < image_size) {
      throw std::runtime_error("Scene framebuffer is too small for policy images");
    }
    egl = std::make_unique<EglContext>();
    mjv_defaultOption(&option);
    mjv_defaultCamera(&camera);
    mjv_defaultScene(&render_scene);
    mjr_defaultContext(&render_context);
    mjv_makeScene(m, &render_scene, 1000);
    mjr_makeContext(m, &render_context, mjFONTSCALE_150);
    mjr_setBuffer(mjFB_OFFSCREEN, &render_context);
  }

  ~Impl()
  {
    mjr_freeContext(&render_context);
    mjv_freeScene(&render_scene);
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
  std::unique_ptr<EglContext> egl;
  mjvScene render_scene{};
  mjrContext render_context{};
  mjvOption option{};
  mjvCamera camera{};
  std::array<int, 8> qpos{};
  std::array<int, 2> cameras{};
  int substeps, object_id, object_qpos, tcp, object_geom, left, right;
  int held_steps = 0;
  double evaluation_initial_z = .015;
  int blue_id = -1, blue_qpos = -1, blue_geom = -1;
  int evaluation_object_id = -1, evaluation_geom = -1;
  Action lower{}, upper{}, last_target{};
};

Simulation::Simulation(const std::string & scene) : impl_(std::make_unique<Impl>(scene)) {}
Simulation::~Simulation() = default;

void Simulation::reset(std::uint64_t seed, const std::vector<double> & object_xy,
  const std::vector<double> & blue_object_xy)
{
  if (!object_xy.empty() && (object_xy.size() != 2 ||
    !std::all_of(object_xy.begin(), object_xy.end(), [](double v) {return std::isfinite(v);})))
  {
    throw std::invalid_argument("object_xy must contain two finite coordinates");
  }
  auto & s = *impl_;
  if ((!blue_object_xy.empty() && (blue_object_xy.size() != 2 ||
      !std::all_of(blue_object_xy.begin(), blue_object_xy.end(),
        [](double v) {return std::isfinite(v);}))) ||
      (!blue_object_xy.empty() && s.blue_qpos < 0)) {
    throw std::invalid_argument("blue_object_xy requires two finite coordinates and a blue cube");
  }
  for (int i = 0; i < 6; ++i) {
    if (initial_pose[i] < s.lower[i] || initial_pose[i] > s.upper[i]) {
      throw std::runtime_error("Starting pose falls outside scene joint limits");
    }
  }
  mj_resetData(s.model.get(), s.data.get());
  std::mt19937_64 random(seed);
  auto * object = s.data->qpos + s.object_qpos;
  object[0] = object_xy.empty() ? .24 + std::uniform_real_distribution<double>(-.025, .025)(random) :
    object_xy[0];
  object[1] = object_xy.empty() ? std::uniform_real_distribution<double>(-.04, .04)(random) :
    object_xy[1];
  // Respect the scene's starting height (e.g. a block on a raised support).
  object[2] = s.model->qpos0[s.object_qpos + 2];
  if (!blue_object_xy.empty()) {
    s.data->qpos[s.blue_qpos] = blue_object_xy[0];
    s.data->qpos[s.blue_qpos + 1] = blue_object_xy[1];
  }
  object[3] = 1.;
  object[4] = object[5] = object[6] = 0.;
  for (int i = 0; i < 8; ++i) {
    const double position = i < 6 ? initial_pose[i] : .03;
    s.data->qpos[s.qpos[i]] = s.data->ctrl[i] = position;
  }
  mj_forward(s.model.get(), s.data.get());
  auto overlapping_blocks = [&s] {
    for (int i = 0; i < s.data->ncon; ++i) {
      const auto & c = s.data->contact[i];
      if (((c.geom1 == s.object_geom && c.geom2 == s.blue_geom) ||
           (c.geom2 == s.object_geom && c.geom1 == s.blue_geom)) && c.dist < -1e-6) {
        return true;
      }
    }
    return false;
  };
  for (int attempt = 0; overlapping_blocks(); ++attempt) {
    if (!object_xy.empty() || attempt >= 32) {
      throw std::invalid_argument("Initial cube positions overlap");
    }
    object[0] = .24 + std::uniform_real_distribution<double>(-.025, .025)(random);
    object[1] = std::uniform_real_distribution<double>(-.04, .04)(random);
    mj_forward(s.model.get(), s.data.get());
  }
  s.last_target = state();
  set_evaluation_target("red");
}

void Simulation::set_evaluation_target(const std::string & color)
{
  auto & s = *impl_;
  if (color != "red" && color != "blue") {
    throw std::invalid_argument("Evaluation target must be red or blue");
  }
  if (color == "blue" && s.blue_id < 0) {
    throw std::invalid_argument("Scene has no blue cube");
  }
  s.evaluation_object_id = color == "blue" ? s.blue_id : s.object_id;
  s.evaluation_geom = color == "blue" ? s.blue_geom : s.object_geom;
  const int address = color == "blue" ? s.blue_qpos : s.object_qpos;
  s.evaluation_initial_z = s.model->qpos0[address + 2];
  s.held_steps = 0;
}

Action Simulation::commanded() const {return impl_->last_target;}

Action Simulation::state() const
{
  const auto & s = *impl_;
  Action result{};
  for (int i = 0; i < 6; ++i) {result[i] = s.data->qpos[s.qpos[i]];}
  result[6] = (s.data->qpos[s.qpos[6]] + s.data->qpos[s.qpos[7]]) / .06;
  return result;
}

Image Simulation::image(int camera)
{
  auto & s = *impl_;
  s.camera.type = mjCAMERA_FIXED;
  s.camera.fixedcamid = s.cameras.at(camera);
  const mjrRect viewport{0, 0, image_size, image_size};
  Image pixels(image_size * image_size * 3);
  mjv_updateScene(s.model.get(), s.data.get(), &s.option, nullptr, &s.camera, mjCAT_ALL,
    &s.render_scene);
  mjr_render(viewport, &s.render_scene, &s.render_context);
  mjr_readPixels(pixels.data(), nullptr, viewport, &s.render_context);
  // OpenGL reads bottom-up. Match the RGB images seen during training.
  constexpr int stride = image_size * 3;
  for (int y = 0; y < image_size / 2; ++y) {
    auto row = pixels.begin() + y * stride;
    std::swap_ranges(row, row + stride, pixels.begin() + (image_size - 1 - y) * stride);
  }
  return pixels;
}

std::array<double, 16> Simulation::tool_pose() const
{
  const auto & s = *impl_;
  const auto * r = s.data->site_xmat + 9 * s.tcp;
  const auto * t = s.data->site_xpos + 3 * s.tcp;
  return {r[0], r[1], r[2], t[0], r[3], r[4], r[5], t[1], r[6], r[7], r[8], t[2], 0, 0, 0, 1};
}

void Simulation::step(const Action & target)
{
  auto & s = *impl_;
  for (int i = 0; i < 7; ++i) {
    if (!std::isfinite(target[i]) || target[i] < s.lower[i] || target[i] > s.upper[i]) {
      throw std::invalid_argument("Invalid simulation target");
    }
  }
  for (int i = 0; i < 7; ++i) {
    const double delta = (i < 6 ? 1.2 : 2.) / fps;
    s.last_target[i] += std::clamp(target[i] - s.last_target[i], -delta, delta);
  }
  std::copy_n(s.last_target.begin(), 6, s.data->ctrl);
  s.data->ctrl[6] = s.data->ctrl[7] = s.last_target[6] * .03;
  for (int i = 0; i < s.substeps; ++i) {mj_step(s.model.get(), s.data.get());}
  if (!std::all_of(s.data->qpos, s.data->qpos + s.model->nq,
      [](double value) {return std::isfinite(value);}))
  {
    throw std::runtime_error("Physics state diverged");
  }
  bool left = false, right = false;
  for (int i = 0; i < s.data->ncon; ++i) {
    const auto & contact = s.data->contact[i];
    int other = -1;
    if (contact.geom1 == s.evaluation_geom) {other = contact.geom2;}
    else if (contact.geom2 == s.evaluation_geom) {other = contact.geom1;}
    left |= other == s.left;
    right |= other == s.right;
  }
  s.held_steps = (left && right && s.data->xpos[3 * s.evaluation_object_id + 2] > s.evaluation_initial_z + .060) ?
    std::min(fps, s.held_steps + 1) : 0;
}

void Simulation::hold()
{
  auto target = state();
  // Hold measured joints, but preserve the last gripper command to keep contact force.
  target[6] = impl_->last_target[6];
  for (int i = 0; i < 6; ++i) {target[i] = std::clamp(target[i], lower()[i], upper()[i]);}
  impl_->last_target = target;
  step(target);
}

std::string Simulation::diagnostics() const
{
  const auto & s=*impl_;
  bool left=false,right=false;
  for(int i=0;i<s.data->ncon;++i) {
    const auto & c=s.data->contact[i]; int other=-1;
    if(c.geom1==s.evaluation_geom) other=c.geom2;
    else if(c.geom2==s.evaluation_geom) other=c.geom1;
    left |= other==s.left; right |= other==s.right;
  }
  const auto * tcp=s.data->site_xpos+3*s.tcp;
  const auto * obj=s.data->xpos+3*s.evaluation_object_id;
  double dx=tcp[0]-obj[0],dy=tcp[1]-obj[1];
  return nlohmann::json{{"sim_time",s.data->time},{"tcp",std::vector<double>(tcp,tcp+3)},
    {"object",std::vector<double>(obj,obj+3)},{"xy_error_m",std::hypot(dx,dy)},
    {"opening",state()[6]},{"commanded_opening",s.last_target[6]},
    {"left_contact",left},{"right_contact",right},{"success",success()}}.dump();
}

std::string Simulation::checkpoint() const
{
  const auto & s=*impl_;
  const unsigned spec=mjSTATE_INTEGRATION;
  std::vector<double> state(mj_stateSize(s.model.get(),spec));
  mj_getState(s.model.get(),s.data.get(),state.data(),spec);
  return nlohmann::json{{"format","episode1.mujoco.integration.v1"},
    {"mujoco_version",mj_versionString()},{"state_spec",spec},{"integration_state",state},
    {"qpos",std::vector<double>(s.data->qpos,s.data->qpos+s.model->nq)},
    {"qvel",std::vector<double>(s.data->qvel,s.data->qvel+s.model->nv)},
    {"ctrl",std::vector<double>(s.data->ctrl,s.data->ctrl+s.model->nu)},
    {"last_target",s.last_target},{"held_steps",s.held_steps},
    {"timestep",s.model->opt.timestep},{"diagnostics",nlohmann::json::parse(diagnostics())}}.dump();
}

bool Simulation::success() const {return impl_->held_steps >= fps;}
const Action & Simulation::lower() const {return impl_->lower;}
const Action & Simulation::upper() const {return impl_->upper;}

}  // namespace episode_vla
