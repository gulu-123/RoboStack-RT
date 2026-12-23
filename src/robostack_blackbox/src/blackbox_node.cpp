#include <sched.h>

#include <chrono>
#include <fstream>
#include <future>
#include <iomanip>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sstream>

#include "robostack_blackbox/can_sniffer.hpp"
#include "robostack_blackbox/disk_guard.hpp"
#include "robostack_blackbox/proc_monitor.hpp"
namespace robostack::blackbox {
namespace fs = std::filesystem;
using namespace std::chrono_literals;
Ns clock_ns(clockid_t domain = CLOCK_MONOTONIC) {
  timespec t{};
  if (clock_gettime(domain, &t))
    throw std::runtime_error("clock_gettime");
  return t.tv_sec * kSecond + t.tv_nsec;
}
struct Message {
  const char* topic;
  const char* type;
  std::shared_ptr<rclcpp::SerializedMessage> bytes;
};
struct Config {
  std::string output;
  Ns pre, post, cool;
  std::uint64_t minimum;
};
struct Capture {
  Ns real, mono;
  TimeWindowBuffer<Frame>::Rows frames;
  TimeWindowBuffer<Message>::Rows messages;
  TimeWindowBuffer<Metrics>::Rows metrics;
  std::size_t can_drops, ros_drops, metric_drops, oversize;
};
std::ofstream file(const fs::path& path) {
  std::ofstream out;
  out.exceptions(std::ios::badbit | std::ios::failbit);
  out.open(path);
  out << std::setprecision(10);
  return out;
}
void events(const fs::path& dir, Ns trigger, Ns stop, Ns saved, Ns rearmed = 0) {
  auto out = file(dir / "events.tmp");
  out << "[{\"event\":\"trigger\",\"monotonic_ns\":" << trigger
      << "}, {\"event\":\"capture_end\",\"monotonic_ns\":" << stop
      << "}, {\"event\":\"dump_complete\",\"monotonic_ns\":" << saved << "}";
  if (rearmed)
    out << ", {\"event\":\"cooldown_end\",\"monotonic_ns\":" << rearmed << "}";
  out << "]\n";
  out.close();
  fs::rename(dir / "events.tmp", dir / "event_log.json");
}
struct Saved {
  fs::path path;
  Ns trigger, end, saved;
};
Saved dump(const Config& cfg, const Capture& c) {
  fs::create_directories(cfg.output);
  const auto free = available(cfg.output);
  if (!enough(free, cfg.minimum))
    throw std::runtime_error("statvfs: below disk watermark; capture refused");
  fs::path dir;
  for (unsigned n = 1;; ++n) {
    std::ostringstream name;
    name << "fault_" << std::setfill('0') << std::setw(3) << n;
    dir = fs::path(cfg.output) / name.str();
    if (fs::create_directory(dir))
      break;
  }
  auto can = file(dir / "can_frames.csv");
  can << "kernel_ts_ns,can_id,dlc,data_hex,parsed_type,seq,left_vel,right_vel,fault_code\n";
  for (const auto& row : c.frames)
    write_frame(can, row.second);
  can.close();
  auto sys = file(dir / "system_metrics.csv");
  sys << "monotonic_ns,cpu_total_pct,mem_used_mb,mem_avail_mb,rt_node_rss_mb,pid\n";
  for (const auto& [t, m] : c.metrics)
    sys << t << ',' << m.cpu << ',' << m.used << ',' << m.available << ',' << m.rss << ',' << m.pid
        << '\n';
  sys.close();
  rosbag2_cpp::Writer writer;
  rosbag2_storage::StorageOptions options;
  options.uri = (dir / "rosbag").string();
  options.storage_id = "mcap";
  writer.open(options);
  std::size_t joints = 0;
  for (const auto& [t, m] : c.messages) {
    const auto stamp = c.real + (t - c.mono);
    writer.write(m.bytes, m.topic, m.type, rclcpp::Time(stamp, RCL_SYSTEM_TIME));
    if (std::string_view(m.topic) == "/joint_states")
      ++joints;
  }
  writer.close();
  auto meta = file(dir / "metadata.tmp");
  meta << "{\n\"trigger_realtime_ns\":" << c.real << ",\n\"trigger_monotonic_ns\":" << c.mono
       << ",\n\"pre_seconds\":" << cfg.pre / kSecond << ",\n\"post_seconds\":" << cfg.post / kSecond
       << ",\n\"cooldown_seconds\":" << cfg.cool / kSecond << ",\n\"free_bytes_before\":" << free
       << ",\n\"min_free_bytes\":" << cfg.minimum << ",\n\"can_frames\":" << c.frames.size()
       << ",\n\"ros_messages\":" << c.messages.size() << ",\n\"joint_states\":" << joints
       << ",\n\"cmd_vel\":" << c.messages.size() - joints
       << ",\n\"metric_samples\":" << c.metrics.size() << ",\n\"capacity_drops_total\":["
       << c.can_drops << ',' << c.ros_drops << ',' << c.metric_drops
       << "],\n\"oversize_total\":" << c.oversize << "}\n";
  meta.close();
  Saved done{dir, c.mono, c.mono + cfg.post, clock_ns()};
  events(dir, done.trigger, done.end, done.saved);
  fs::rename(dir / "metadata.tmp", dir / "metadata.json");
  return done;
}
class Recorder : public rclcpp::Node {
 public:
  Recorder()
      : Node("blackbox_node"),
        cfg_{declare_parameter("output_dir", "blackbox_records"), duration("pre_seconds", 10),
             duration("post_seconds", 5), duration("cooldown_seconds", 20),
             static_cast<std::uint64_t>(declare_parameter("min_free_mib", 1024)) * 1048576ULL},
        bus_(declare_parameter("interface", "vcan0")),
        proc_(declare_parameter("target_pid", 0)),
        gate_(cfg_.post, cfg_.cool),
        frames_(cfg_.pre, 65536),
        messages_(cfg_.pre, kRosCapacity),
        metrics_(cfg_.pre, 2048) {
    subscribe("/joint_states", "sensor_msgs/msg/JointState");
    subscribe("/diff_drive_controller/cmd_vel", "geometry_msgs/msg/TwistStamped");
    // Procfs reads must not delay the CAN / subscriptions callback group.
    proc_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sample_ = create_wall_timer(
        100ms,
        [this] {
          const auto value = proc_.sample();
          metrics_.push(clock_ns(), value);
        },
        proc_group_);
    timer_ = create_wall_timer(1ms, [this] { poll(); });
    RCLCPP_INFO(get_logger(), "Blackbox armed (SCHED_OTHER)");
  }

 private:
  Ns duration(const char* key, int value) {
    int n = declare_parameter(key, value);
    if (n < 0 || n > 120)
      throw std::invalid_argument(key);
    return n * kSecond;
  }
  void subscribe(const char* topic, const char* type) {
    subscriptions_.push_back(create_generic_subscription(
        topic, type, rclcpp::SensorDataQoS().keep_last(64),
        [this, topic, type](std::shared_ptr<rclcpp::SerializedMessage> msg) {
          if (msg->capacity() > 16384) {
            ++oversize_;
            return;
          }
          messages_.push(clock_ns(), Message{topic, type, std::move(msg)});
        }));
  }
  void poll() {
    for (int i = 0; i < 256; ++i) {
      auto item = bus_.read();
      if (!item)
        break;
      const auto stamp = item->realtime;
      if (is_fault(item->raw)) {
        const auto a = clock_ns();
        const auto real = clock_ns(CLOCK_REALTIME);
        const auto b = clock_ns();
        // Estimate monotonic time of kernel arrival, excluding executor latency.
        const auto mono = a + (b - a) / 2 - (real - stamp);
        if (gate_.trigger(mono)) {
          real_ = stamp;
          mono_ = mono;
          frames_.freeze(real_);
          messages_.freeze(mono_);
          metrics_.freeze(mono_);
          RCLCPP_INFO(get_logger(), "EMCY: collecting post-trigger tail");
        }
      }
      frames_.push(stamp, std::move(*item));
    }
    auto t = clock_ns();
    if (pending_.valid() && pending_.wait_for(0s) == std::future_status::ready) {
      try {
        saved_ = pending_.get();
        RCLCPP_INFO(get_logger(), "Saved %s", saved_->path.c_str());
      } catch (const std::exception& ex) {
        RCLCPP_WARN(get_logger(), "Dump failed: %s", ex.what());
      }
      gate_.finish(t);
    }
    if (gate_.rearm(t) && saved_) {
      const auto s = *saved_;
      saved_.reset();
      log_ =
          std::async(std::launch::async, [s, t] { events(s.path, s.trigger, s.end, s.saved, t); });
    }
    if (log_.valid() && log_.wait_for(0s) == std::future_status::ready) {
      try {
        log_.get();
      } catch (const std::exception& e) {
        RCLCPP_WARN(get_logger(), "%s", e.what());
      }
    }
    if (!gate_.begin_dump(t))
      return;
    Capture batch{real_,
                  mono_,
                  frames_.take(real_ + cfg_.post),
                  messages_.take(mono_ + cfg_.post),
                  metrics_.take(mono_ + cfg_.post),
                  frames_.drops(),
                  messages_.drops(),
                  metrics_.drops(),
                  oversize_};
    pending_ = std::async(std::launch::async, dump, cfg_, std::move(batch));
  }
  Config cfg_;
  CanSniffer bus_;
  ProcMonitor proc_;
  Gate gate_;
  TimeWindowBuffer<Frame> frames_;
  TimeWindowBuffer<Message> messages_;
  TimeWindowBuffer<Metrics> metrics_;
  Ns real_ = 0, mono_ = 0;
  std::size_t oversize_ = 0;
  std::optional<Saved> saved_;
  std::future<Saved> pending_;
  std::future<void> log_;
  std::vector<std::shared_ptr<rclcpp::GenericSubscription>> subscriptions_;
  rclcpp::CallbackGroup::SharedPtr proc_group_;
  rclcpp::TimerBase::SharedPtr sample_, timer_;
};
}  // namespace robostack::blackbox
int main(int argc, char** argv) {
  sched_param ordinary{};
  if (sched_setscheduler(0, SCHED_OTHER, &ordinary) != 0)
    return 2;
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<robostack::blackbox::Recorder>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("blackbox"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
