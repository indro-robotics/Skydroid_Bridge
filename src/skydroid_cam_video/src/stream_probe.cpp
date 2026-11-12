#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <foxglove_msgs/msg/compressed_video.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace
{

using Clock = std::chrono::steady_clock;

double since(Clock::time_point t)
{
  return std::chrono::duration<double>(Clock::now() - t).count();
}

int usage()
{
  std::fprintf(stderr,
    "usage: stream_probe image <topic> <seconds> [first-frame-wait-s]\n"
    "       stream_probe packets <topic> <seconds> [first-packet-wait-s]\n"
    "       stream_probe compressed <topic> <seconds> [first-image-wait-s]\n"
    "       stream_probe info <topic> <seconds> [first-message-wait-s]\n"
    "       stream_probe publishers <topic> <discovery-wait-s>\n");
  return 2;
}

struct Window
{
  int count{0};
  Clock::time_point first;
  Clock::time_point last;
  double age_sum_ms{0.0};

  void add(rclcpp::Node & node, const builtin_interfaces::msg::Time & stamp)
  {
    const auto now = Clock::now();
    if (count == 0) {
      first = now;
    }
    last = now;
    count++;
    age_sum_ms += (node.now() - rclcpp::Time(stamp)).seconds() * 1000.0;
  }

  double rate() const
  {
    const double span = std::chrono::duration<double>(last - first).count();
    return count > 1 && span > 0.0 ? (count - 1) / span : 0.0;
  }
};

void spin_until(rclcpp::executors::SingleThreadedExecutor & exec, const std::function<bool()> & done)
{
  while (rclcpp::ok() && !done()) {
    exec.spin_once(std::chrono::milliseconds(10));
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);
  if (args.size() < 4) {
    return usage();
  }
  const std::string mode = args[1];
  const std::string topic = args[2];
  auto node = std::make_shared<rclcpp::Node>("stream_probe_" + std::to_string(getpid()));
  rclcpp::executors::SingleThreadedExecutor exec;
  const char * reliable_env = std::getenv("PROBE_RELIABLE");
  const rclcpp::QoS qos = reliable_env && std::string(reliable_env) == "1" ?
    rclcpp::QoS(5).reliable() : rclcpp::QoS(rclcpp::SensorDataQoS());
  exec.add_node(node);
  int rc = 1;

  if (mode == "image" || mode == "packets" || mode == "compressed" || mode == "info") {
    const double seconds = std::atof(args[3].c_str());
    const double wait = args.size() > 4 ? std::atof(args[4].c_str()) : 15.0;
    Window w;
    std::string encoding;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t step = 0;
    double luma_sum = 0.0;
    double fx = 0.0;
    double fy = 0.0;
    rclcpp::SubscriptionBase::SharedPtr sub;
    if (mode == "image") {
      sub = node->create_subscription<sensor_msgs::msg::Image>(
        topic, qos, [&](sensor_msgs::msg::Image::ConstSharedPtr m) {
          w.add(*node, m->header.stamp);
          encoding = m->encoding;
          width = m->width;
          height = m->height;
          step = m->step;
          uint64_t sum = 0;
          size_t n = 0;
          for (size_t i = 0; i < m->data.size(); i += 101, ++n) {
            sum += m->data[i];
          }
          luma_sum += n ? static_cast<double>(sum) / n : 0.0;
        });
    } else if (mode == "packets") {
      sub = node->create_subscription<foxglove_msgs::msg::CompressedVideo>(
        topic, qos, [&](foxglove_msgs::msg::CompressedVideo::ConstSharedPtr m) {
          w.add(*node, m->timestamp);
          encoding = m->format;
          width += m->data.size() > 0 ? 1 : 0;
        });
    } else if (mode == "compressed") {
      sub = node->create_subscription<sensor_msgs::msg::CompressedImage>(
        topic, qos, [&](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) {
          w.add(*node, m->header.stamp);
          encoding = m->format;
          width += m->data.size() > 0 ? 1 : 0;
        });
    } else {
      sub = node->create_subscription<sensor_msgs::msg::CameraInfo>(
        topic, qos, [&](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
          w.add(*node, m->header.stamp);
          width = m->width;
          height = m->height;
          fx = m->k[0];
          fy = m->k[4];
        });
    }
    const auto start = Clock::now();
    spin_until(exec, [&]() {return w.count > 0 || since(start) > wait;});
    if (w.count > 0) {
      const auto t0 = Clock::now();
      spin_until(exec, [&]() {return since(t0) > seconds;});
    }
    if (mode == "image") {
      std::printf("count %d fps %.2f width %u height %u step %u encoding %s mean_byte %.1f stamp_age_ms %.1f\n",
        w.count, w.rate(), width, height, step, encoding.empty() ? "none" : encoding.c_str(),
        w.count ? luma_sum / w.count : 0.0, w.count ? w.age_sum_ms / w.count : 0.0);
    } else if (mode == "packets" || mode == "compressed") {
      std::printf("count %d rate %.2f format %s nonempty %u stamp_age_ms %.1f\n", w.count, w.rate(),
        encoding.empty() ? "none" : encoding.c_str(), width, w.count ? w.age_sum_ms / w.count : 0.0);
    } else {
      std::printf("count %d rate %.2f width %u height %u fx %.3f fy %.3f\n", w.count, w.rate(),
        width, height, fx, fy);
    }
    rc = w.count > 0 ? 0 : 1;
  } else if (mode == "publishers") {
    const double wait = std::atof(args[3].c_str());
    const auto start = Clock::now();
    spin_until(exec, [&]() {return since(start) > wait;});
    const size_t n = node->count_publishers(topic);
    std::printf("publishers %zu\n", n);
    rc = 0;
  } else {
    rc = usage();
  }
  rclcpp::shutdown();
  return rc;
}
