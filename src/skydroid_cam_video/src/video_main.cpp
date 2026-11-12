#include <gst/gst.h>
#include <pthread.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "skydroid_cam_video/parameters.hpp"
#include "skydroid_cam_video/stream_core.hpp"
#include "skydroid_cam_video/video_node.hpp"

namespace
{

constexpr const char * kNoRos = "--no-ros";

// The ROS console line form, so one log reader serves both entries.
skydroid_cam_video::LogSink stderr_log(const std::string & name)
{
  return [name](skydroid_cam_video::LogLevel level, const std::string & text) {
           const char * tag = "INFO";
           switch (level) {
             case skydroid_cam_video::LogLevel::Warn: tag = "WARN"; break;
             case skydroid_cam_video::LogLevel::Error: tag = "ERROR"; break;
             case skydroid_cam_video::LogLevel::Fatal: tag = "FATAL"; break;
             default: break;
           }
           const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch()).count();
           std::fprintf(stderr, "[%s] [%lld.%09lld] [%s]: %s\n", tag, static_cast<long long>(ns / 1000000000),
             static_cast<long long>(ns % 1000000000), name.c_str(), text.c_str());
         };
}

// EOF on a stdin pipe means the parent exited without a stop; SIGINT takes the stop path the parent uses.
void stop_on_stdin_eof()
{
  struct stat in;
  if (fstat(STDIN_FILENO, &in) != 0 || !S_ISFIFO(in.st_mode)) {
    return;
  }
  std::thread([] {
      char buf[256];
      ssize_t n;
      while ((n = read(STDIN_FILENO, buf, sizeof buf)) > 0 || (n < 0 && errno == EINTR)) {
      }
      kill(getpid(), SIGINT);
    }).detach();
}

int run_without_ros(int argc, char ** argv)
{
  using namespace skydroid_cam_video;
  gst_init(nullptr, nullptr);
  LogSink log = stderr_log("video_node");
  try {
    ArgvParameters params(std::vector<std::string>(argv + 2, argv + argc));
    const NodeConfig config = read_parameters(params, false, media_root());
    params.check_all_read();
    log = stderr_log(snapshot_basename(config.camera_topic) + "_video");
    // Every thread inherits the mask, so SIGINT and SIGTERM reach the wait below and never a streaming thread.
    sigset_t stop_signals;
    sigemptyset(&stop_signals);
    sigaddset(&stop_signals, SIGINT);
    sigaddset(&stop_signals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &stop_signals, nullptr);
    stop_on_stdin_eof();
    StreamCore core(config, false, log, StreamCore::Hooks{});
    core.start();
    int sig = 0;
    sigwait(&stop_signals, &sig);
    core.stop();
  } catch (const std::invalid_argument & e) {
    log(LogLevel::Fatal, e.what());
    return 1;
  }
  return 0;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc > 1 && std::string(argv[1]) == kNoRos) {
    return run_without_ros(argc, argv);
  }
  rclcpp::init(argc, argv);
  stop_on_stdin_eof();
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<skydroid_cam_video::VideoNode>(rclcpp::NodeOptions()));
  } catch (const std::invalid_argument &) {
    // The node constructor has already logged the parameter at FATAL.
    rc = 1;
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("skydroid_cam_video"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
