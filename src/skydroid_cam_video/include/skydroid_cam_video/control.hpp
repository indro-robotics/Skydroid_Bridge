#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace skydroid_cam_video
{

struct ControlRequest
{
  enum class Op { Status, Record, Snapshot, Invalid };
  Op op{Op::Invalid};
  bool value{false};
  // Tab fields of a record start or a snapshot; absent on the space separated forms.
  std::optional<std::string> stem;
  std::optional<std::string> path;
  std::optional<std::string> cap_dir;
  std::optional<int64_t> segment_s;
  std::optional<std::string> format;
  std::optional<int64_t> min_free_mb;
  std::optional<int64_t> max_mb;
  // Why a request with fields is invalid; empty for an unknown request.
  std::string error;
};

// Space form: status, record_host true|false, snapshot; tab form adds key=value fields to record_host true and snapshot.
ControlRequest parse_control_request(const std::string & line);

// s as a JSON string with its quotes; control characters escaped, other bytes kept.
std::string json_string(const std::string & s);

// Answers one request line per connection on a local stream socket; peers of another user are refused.
class ControlServer
{
public:
  using Handler = std::function<std::string(const std::string &)>;

  // name is @<abstract name> or an absolute path; throws std::runtime_error naming the socket.
  ControlServer(const std::string & name, Handler handler);
  ~ControlServer();
  ControlServer(const ControlServer &) = delete;
  ControlServer & operator=(const ControlServer &) = delete;

  // Closes the socket and waits for the requests in progress.
  void stop();

private:
  void accept_loop();
  void serve(int fd);

  std::string name_;
  Handler handler_;
  int fd_{-1};
  std::atomic<bool> stopping_{false};
  std::thread thread_;
  std::mutex mutex_;
  std::condition_variable idle_;
  int active_{0};
};

}  // namespace skydroid_cam_video
