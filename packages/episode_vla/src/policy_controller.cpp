#include "execution.hpp"
#include "chunk_progress.hpp"

#include <boost/asio.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <nlohmann/json.hpp>
#include <png.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <future>
#include <mutex>
#include <regex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace episode_vla {
namespace {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace ws = beast::websocket;
using tcp = net::ip::tcp;
using Json = nlohmann::json;
using namespace std::chrono_literals;

constexpr char protocol[] = "episode-vla/1";
constexpr char schema[] = "episode1.urdf.absolute_rad_gripper01.v1";
constexpr std::size_t max_message = 8 * 1024 * 1024;

std::string encode_image(const Image & pixels)
{
  if (pixels.size() != image_size * image_size * 3) {
    throw std::runtime_error("Invalid RGB observation size");
  }
  png_image image{};
  image.version = PNG_IMAGE_VERSION;
  image.width = image.height = image_size;
  image.format = PNG_FORMAT_RGB;
  png_alloc_size_t size = 0;
  if (!png_image_write_to_memory(&image, nullptr, &size, 0, pixels.data(), 0, nullptr)) {
    throw std::runtime_error("Could not size RGB PNG");
  }
  std::vector<unsigned char> png(size);
  if (!png_image_write_to_memory(&image, png.data(), &size, 0, pixels.data(), 0, nullptr)) {
    throw std::runtime_error("Could not encode RGB PNG");
  }
  constexpr char alphabet[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string result;
  result.reserve(((size + 2) / 3) * 4);
  for (std::size_t i = 0; i < size; i += 3) {
    const unsigned a = png[i];
    const unsigned b = i + 1 < size ? png[i + 1] : 0;
    const unsigned c = i + 2 < size ? png[i + 2] : 0;
    result.push_back(alphabet[a >> 2]);
    result.push_back(alphabet[((a & 3) << 4) | (b >> 4)]);
    result.push_back(i + 1 < size ? alphabet[((b & 15) << 2) | (c >> 6)] : '=');
    result.push_back(i + 2 < size ? alphabet[c & 63] : '=');
  }
  return result;
}

class PolicyClient {
public:
  explicit PolicyClient(const std::string & url)
  {
    const std::regex format(R"(ws://(\[[^\]]+\]|[^/:?#]+)(:([0-9]+))?(/[^#]*)?)");
    std::smatch match;
    if (!std::regex_match(url, match, format)) {
      throw std::invalid_argument("Expected a ws://host[:port][/path] policy URL");
    }
    authority_ = match[1].str() + match[2].str();
    host_ = match[1];
    if (host_.front() == '[') {host_ = host_.substr(1, host_.size() - 2);}
    port_ = match[3].matched ? match[3].str() : "80";
    path_ = match[4].matched ? match[4].str() : "/";
  }

  void close() noexcept
  {
    if (socket_ && socket_->is_open()) {
      try {
        operation(Clock::now() + 1s,
          [&](auto done) {socket_->async_close(ws::close_code::normal, done);});
      } catch (const std::exception &) {
        // The peer may already be gone; the socket still needs to be released.
      }
    }
    socket_.reset();
  }

  Chunk infer(
    const Snapshot & snapshot, const std::string & session,
    std::uint64_t sequence, const std::string & prompt)
  {
    Json request{
      {"protocol", protocol}, {"schema", schema}, {"session", session},
      {"sequence", sequence}, {"fps", fps}, {"prompt", prompt}, {"state", snapshot.state}, {"commanded", snapshot.commanded},
      {"images", {{"front", encode_image(snapshot.images[0])},
                  {"wrist", encode_image(snapshot.images[1])}}}
    };
    const std::string wire = request.dump();
    const auto deadline = Clock::now() + 5s;
    try {
      if (!socket_) {connect(deadline);}
      operation(deadline, [&](auto done) {
        socket_->async_write(net::buffer(wire), [done](auto error, std::size_t) {done(error);});
      });
      const auto response = receive(deadline);
      for (const auto * name : {"protocol", "schema", "session", "sequence", "fps"}) {
        if (response.at(name) != request.at(name)) {
          throw std::runtime_error(std::string("Policy response mismatch: ") + name);
        }
      }
      if (response.contains("error")) {
        throw std::runtime_error(response.at("error").get<std::string>());
      }
      const auto & rows = response.at("actions");
      if (!rows.is_array() || rows.size() < 2 || rows.size() > 256) {
        throw std::runtime_error("Invalid action chunk size");
      }
      Chunk chunk;
      chunk.reserve(rows.size());
      for (const auto & row : rows) {
        if (!row.is_array() || row.size() != 7) {
          throw std::runtime_error("Action must have seven values");
        }
        Action action{};
        for (std::size_t i = 0; i < action.size(); ++i) {
          if (!row[i].is_number()) {throw std::runtime_error("Non-numeric policy action");}
          action[i] = row[i].get<double>();
          if (!std::isfinite(action[i])) {throw std::runtime_error("Nonfinite policy action");}
        }
        chunk.push_back(action);
      }
      return chunk;
    } catch (...) {
      // A timed-out connection may still receive an old response. Discard it without retry.
      socket_.reset();
      throw;
    }
  }

private:
  template<class Start>
  void operation(Clock::time_point deadline, Start start)
  {
    if (Clock::now() >= deadline) {throw std::runtime_error("Policy request deadline exceeded");}
    boost::system::error_code result;
    bool timed_out = false;
    net::steady_timer timer(io_, deadline);
    timer.async_wait([&](const auto & error) {
      if (!error) {
        timed_out = true;
        resolver_.cancel();
        boost::system::error_code ignored;
        socket_->next_layer().close(ignored);
      }
    });
    start([&](const auto & error) {
      result = error;
      timer.cancel();
    });
    io_.restart();
    io_.run();
    if (timed_out) {throw std::runtime_error("Policy request deadline exceeded");}
    if (result) {throw boost::system::system_error(result);}
  }

  void connect(Clock::time_point deadline)
  {
    socket_ = std::make_unique<ws::stream<tcp::socket>>(io_);
    tcp::resolver::results_type addresses;
    operation(deadline, [&](auto done) {
      resolver_.async_resolve(host_, port_, [&, done](auto error, auto results) {
        addresses = std::move(results);
        done(error);
      });
    });
    operation(deadline, [&](auto done) {
      net::async_connect(socket_->next_layer(), addresses,
        [done](auto error, const auto &) {done(error);});
    });
    socket_->read_message_max(max_message);
    socket_->text(true);
    operation(deadline, [&](auto done) {socket_->async_handshake(authority_, path_, done);});
    const auto metadata = receive(deadline);
    if (metadata.at("protocol") != protocol || metadata.at("schema") != schema ||
      metadata.at("fps") != fps)
    {
      throw std::runtime_error("Policy server is incompatible");
    }
  }

  Json receive(Clock::time_point deadline)
  {
    beast::flat_buffer message(max_message);
    operation(deadline, [&](auto done) {
      socket_->async_read(message, [done](auto error, std::size_t) {done(error);});
    });
    if (!socket_->got_text()) {throw std::runtime_error("Expected a JSON text message");}
    return Json::parse(beast::buffers_to_string(message.data()));
  }

  std::string host_, port_, authority_, path_;
  net::io_context io_;
  tcp::resolver resolver_{io_};
  std::unique_ptr<ws::stream<tcp::socket>> socket_;
};

class InferenceWorker {
public:
  explicit InferenceWorker(const std::string & url)
  : client_(url), thread_([this] {run();}) {}

  ~InferenceWorker()
  {
    {
      std::lock_guard lock(mutex_);
      stopping_ = true;
      work_.reset();
    }
    ready_.notify_one();
    thread_.join();
  }

  std::future<Chunk> submit(
    std::shared_ptr<const Snapshot> snapshot, std::string session,
    std::uint64_t sequence, std::string prompt)
  {
    std::packaged_task<Chunk()> task(
      [this, snapshot = std::move(snapshot), session = std::move(session),
        sequence, prompt = std::move(prompt)] {
        return client_.infer(*snapshot, session, sequence, prompt);
      });
    auto future = task.get_future();
    {
      std::lock_guard lock(mutex_);
      work_.emplace(std::move(task));
    }
    ready_.notify_one();
    return future;
  }

private:
  void run()
  {
    while (true) {
      std::packaged_task<Chunk()> task;
      {
        std::unique_lock lock(mutex_);
        ready_.wait(lock, [this] {return stopping_ || work_.has_value();});
        if (stopping_) {break;}
        task = std::move(*work_);
        work_.reset();
      }
      // Only the worker touches the connection. The lock protects the handoff, not inference.
      task();
    }
    client_.close();
  }

  PolicyClient client_;
  std::mutex mutex_;
  std::condition_variable ready_;
  bool stopping_ = false;
  std::optional<std::packaged_task<Chunk()>> work_;
  std::thread thread_;
};

double seconds(Clock::duration duration)
{
  return std::chrono::duration<double>(duration).count();
}

}  // namespace

struct Controller::Impl {
  Impl(const std::string & url, Action lo, Action hi, bool prefix_match, bool serial_join)
  : lower(lo), upper(hi), worker(url), progress(prefix_match,serial_join) {}

  void end(std::string next, std::string reason)
  {
    session.clear();
    progress.clear();
    state = std::move(next);
    detail = std::move(reason);
  }

  Action lower, upper;
  InferenceWorker worker;
  std::future<Chunk> pending;
  ChunkProgress progress;
  Action request_origin{}, request_command{};
  std::uint64_t request_revision=0;
  int stalls=0;
  bool replan_needed=false;
  std::string session, prompt, inflight_session;
  std::string state = "IDLE", detail = "No active instruction";
  std::uint64_t sequence = 0;
  std::optional<std::uint64_t> last_observation;
  Clock::time_point started{}, last_action{}, stage_changed{}, request_captured{}, submitted{};
  double latency_budget = .45;
  bool holding_after_action = false;
  Metrics metrics;
};

Controller::Controller(const std::string & url, Action lower, Action upper, bool prefix_match, bool serial_join)
: impl_(std::make_unique<Impl>(url, lower, upper, prefix_match,serial_join)) {}
Controller::~Controller() = default;

void Controller::start(const std::string & prompt)
{
  if (active()) {throw std::invalid_argument("A task is already active; cancel first");}
  const auto count = std::count_if(prompt.begin(), prompt.end(), [](unsigned char c) {
    return (c & 0xc0) != 0x80;
  });
  if (prompt.find_first_not_of(" \t\r\n") == std::string::npos || count > 500) {
    throw std::invalid_argument("Provide a nonempty language instruction of at most 500 characters");
  }
  auto & s = *impl_;
  s.prompt = prompt;
  s.session = boost::uuids::to_string(boost::uuids::random_generator()());
  s.progress.reset();
  s.stalls=0; s.replan_needed=false;
  s.latency_budget=.45;
  s.holding_after_action=false;
  s.metrics=Metrics{};
  s.stage_changed=Clock::time_point{};
  s.state = "WAITING";
  s.detail = "Waiting for first policy chunk";
  s.started = s.last_action = Clock::now();
  s.last_observation.reset();
}

void Controller::cancel() {impl_->end("CANCELLED", "Cancelled by user");}
void Controller::reset() {impl_->end("IDLE", "Ready for a new instruction");}
void Controller::finish()
{
  impl_->end("SUCCEEDED", "Object lift and bilateral contact sustained for one second");
}
void Controller::fault(std::string reason) {impl_->end("FAULT", std::move(reason));}
bool Controller::active() const {return !impl_->session.empty();}
const std::string & Controller::state() const {return impl_->state;}
const std::string & Controller::detail() const {return impl_->detail;}
const Metrics & Controller::metrics() const {return impl_->metrics;}

//检查动作余量、快照和在途请求
//收块 → 试接新块 → 选本步动作 → 判断要不要补块，最后返回一条七维目标或空值。
std::optional<Action> Controller::tick(std::shared_ptr<const Snapshot> snapshot,
  const Action & measured, const Action & commanded)
{
  auto & s = *impl_;
  const auto now = Clock::now();
  const double instant=seconds(now.time_since_epoch());
  try {
    const auto revision=s.progress.revision;
    s.progress.observe(measured, commanded);
    if (revision != s.progress.revision) {s.stage_changed=now;}
  }
  catch (const std::exception & error) {fault(error.what()); return std::nullopt;}
  if (s.pending.valid() && s.pending.wait_for(0s) == std::future_status::ready) {
    try {
      auto chunk = s.pending.get();
      // A response from an earlier task must never reach the actuators.
      if (s.inflight_session == s.session) {
        s.metrics.last_inference_s = seconds(now - s.submitted);
        s.latency_budget = std::clamp(std::max(s.metrics.last_inference_s, .9 * s.latency_budget), .35, 1.);
        for (const auto & row : chunk) {
          for (std::size_t i = 0; i < row.size(); ++i) {
            if (row[i] < s.lower[i] || row[i] > s.upper[i]) {
              throw std::runtime_error("Policy output outside joint/gripper limits");
            }
          }
        }
        auto admission=s.progress.replace(std::move(chunk),
          seconds(s.request_captured.time_since_epoch()), instant,
          s.request_origin, s.request_command, s.request_revision);
        s.replan_needed=admission != ChunkProgress::Admission::accepted;
        if (admission == ChunkProgress::Admission::accepted) {++s.metrics.accepted_chunks;
          s.metrics.serial_join_chunks+=s.progress.last_serial_join ? 1 : 0;}
        else if (admission == ChunkProgress::Admission::expired) {++s.metrics.expired_chunks;}
        else {++s.metrics.rejected_chunks;
          ++s.metrics.admission_rejections[s.progress.last_rejection];}
      }
    } catch (const std::exception & error) {
      ++s.metrics.inference_failures;
      if (s.inflight_session == s.session) {fault(std::string("Policy failed: ") + error.what());}
    }
  }
  if (!active()) {
    ++s.metrics.hold_ticks;
    return std::nullopt;
  }
  if (now - s.started > 30s) {
    fault("Task deadline exceeded; measured-position hold");
    return std::nullopt;
  }
  if (!snapshot || snapshot->captured > now || now - snapshot->captured > 250ms) {
    fault("Missing or stale observation");
    return std::nullopt;
  }
  //它根据当前块的播放进度和跟踪误差，取出这一轮要用的一行
  auto action=s.progress.sample(instant);
  s.metrics.slow_ticks+=s.progress.slowed ? 1 : 0;
  s.metrics.tracking_error_rad=s.progress.tracking_error;
  s.metrics.limit_gap_rad=s.progress.limit_gap;
  s.metrics.action_index=s.progress.phase;
  if (s.progress.replan) {
    s.replan_needed=true;
    ++s.metrics.replans;
    if (s.progress.stalled) {
      ++s.metrics.playback_stalls;
      ++s.progress.revision;
      s.stage_changed=now;
      if (++s.stalls >= 3) {
        fault("Repeated execution stalls; measured-position hold");
        return std::nullopt;
      }
    } else {
      // The pending result must still pass its own age, gripper revision and
      // geometry checks. Retiring the previous buffer alone cannot stale it.
      ++s.metrics.buffer_expirations;
    }
  }
  if (!s.pending.valid() && (s.replan_needed || s.progress.remaining(instant) <= s.latency_budget + .25) &&
    (!s.last_observation || snapshot->sequence > *s.last_observation) &&
    snapshot->captured >= s.stage_changed)
  {
    s.last_observation = snapshot->sequence;
    s.request_captured = snapshot->captured;
    s.request_origin = snapshot->state;
    s.request_command = commanded;
    s.request_revision = s.progress.revision;
    s.inflight_session = s.session;
    s.submitted = now;
    s.replan_needed=false;
    s.pending = s.worker.submit(std::move(snapshot), s.session, ++s.sequence, s.prompt);
  }
  if (action) {
    if (s.holding_after_action) {
      ++s.metrics.recoveries;
      s.metrics.max_action_gap_s=std::max(s.metrics.max_action_gap_s, seconds(now-s.last_action));
      s.holding_after_action=false;
    }
    s.metrics.action_gap_s=0.;
    s.state="RUNNING";
    s.detail="Feedback-governed continuous joint servo";
    s.last_action=now;
    return action;
  }
  ++s.metrics.hold_ticks;
  s.metrics.action_gap_s=seconds(now-s.last_action);
  if (s.state != "WAITING") {
    s.holding_after_action=true;
    s.metrics.max_action_gap_s=std::max(s.metrics.max_action_gap_s, s.metrics.action_gap_s);
  }
  // Allow two recent round trips and a fresh camera tick. Retrying cannot
  // reset this budget: it is measured from the last usable action.
  const double recovery_s=std::clamp(2. * s.latency_budget + .2, .9, 1.5);
  if (s.metrics.action_gap_s > (s.state == "WAITING" ? 5. : recovery_s)) {
    fault("Action stream underrun; measured-position hold");
  }
  return std::nullopt;
}

}  // namespace episode_vla
