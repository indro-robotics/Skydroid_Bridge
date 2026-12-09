#pragma once

#include <gst/gst.h>
#include <gst/app/gstappsink.h>
#include <gst/video/video.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "skydroid_cam_video/control.hpp"
#include "skydroid_cam_video/parameters.hpp"
#include "skydroid_cam_video/pipeline.hpp"

namespace skydroid_cam_video
{

enum class LogLevel { Info, Warn, Error, Fatal };
using LogSink = std::function<void(LogLevel, const std::string &)>;

std::string format(const char * fmt, ...) __attribute__((format(printf, 1, 2)));

// ~/skydroid_media of the user the node runs as; the default record and snapshot folders lie under it.
std::string media_root();

// True when the Jetson decoder and converter are installed and the decoder keeps a rank above none.
bool hardware_decoder_present();

struct FrameInfo
{
  GstVideoInfo info;
  // ROS encoding of the frame format; empty when none maps.
  std::string encoding;
  // Pipeline opens of this process up to the one that decoded the frame.
  uint64_t open{0};
};

// Where one recording series goes and the limits it is checked against.
struct RecordTarget
{
  std::string dir;
  // File name head before _<nnn>.<ext>; <camera>_<stamp>_<stream> by default, stamped at the series start.
  std::string base;
  std::string cap_dir;
  int segment_s{0};
  RecordFormat format{RecordFormat::Mp4};
};

// One photo written to an exact path, checked against the media folder limits.
struct PhotoTarget
{
  std::string path;
  std::string cap_dir;
  int64_t min_free_mb{0};
  int64_t max_mb{0};
};

struct RuntimeChange
{
  std::optional<bool> record;
  std::optional<int64_t> min_free_mb;
  std::optional<int64_t> dir_max_mb;
  std::optional<std::vector<Sink>> sinks;
  std::optional<std::string> snapshot_dir;
  std::optional<double> max_fps;
};

// One camera stream pulled once and fanned out with no ROS entity; the ROS node adds its topics through the hooks.
class StreamCore
{
public:
  struct Hooks
  {
    // A decoded frame inside the rate cap, on the pipeline thread.
    std::function<void(GstSample *, GstElement *, const FrameInfo &)> frame;
    // One access unit, on a streaming thread.
    std::function<void(GstSample *, GstElement *)> packet;
    // The stream ended its own recording; never runs under a core lock.
    std::function<void()> record_stopped;
    // A record request of the control socket; unset applies it to the core.
    std::function<std::pair<bool, std::string>(bool)> record_request;
    // Runs before the process exits on a failed stream.
    std::function<void()> before_exit;
  };

  StreamCore(const NodeConfig & config, bool ros, LogSink log_sink, Hooks hooks);
  ~StreamCore();
  StreamCore(const StreamCore &) = delete;
  StreamCore & operator=(const StreamCore &) = delete;

  // Opens the control socket, then starts the pipeline thread; throws std::invalid_argument when the socket fails.
  void start();
  // Closes the control socket, then ends the stream with EOS so the camera receives the RTSP TEARDOWN.
  void stop();

  // '' when applied, else the refusal; a record start is checked for space and cap, a running recording is not.
  std::string apply(const RuntimeChange & change);
  bool recording() const;
  std::string record_dir() const;
  // (written, file path or refusal); a target writes that path, none names the photo in snapshot_dir.
  std::pair<bool, std::string> snapshot(const std::optional<PhotoTarget> & target);
  // Returns (accepted, reply message).
  std::pair<bool, std::string> record(bool on);
  std::string status_json() const;
  std::string control(const std::string & line);

private:
  struct Attempt
  {
    GstElement * pipeline{nullptr};
    GstAppSink * frames{nullptr};
    GstAppSink * packets{nullptr};
    bool decoder_probe{false};
  };

  void log(LogLevel level, const std::string & text) const;
  std::string describe_pipeline();
  bool open_pipeline(const std::string & description, Attempt & attempt);
  void close_pipeline(Attempt & attempt, bool drain);
  // Closes the open segment of the record branch alone, for a failure elsewhere in the pipeline.
  void finalize_record(Attempt & attempt);
  bool from_record_branch(GstElement * pipeline, GstObject * source) const;
  void run_pipeline();
  [[noreturn]] void fail_and_exit();
  bool handle_frame(GstSample * sample, GstElement * sink);
  void handle_packet(GstSample * sample, GstElement * sink);
  // Empty when recording may start, else the refusal with the way out.
  std::string record_refusal() const;
  void check_record_space();
  // Stops the recording once the folder reached the cap and the segment open at that tick closed, with segment_s 0 at the crossing.
  void check_record_cap(std::chrono::steady_clock::time_point now);
  void stop_recording(const std::string & line);
  std::string snapshot_directory() const;
  void read_stream_caps(GstPad * pad);
  // '' when the fields of a record start or snapshot request are valid; a record target is staged for the start.
  std::string stage_record(const ControlRequest & request);
  std::optional<PhotoTarget> photo_target(const ControlRequest & request, std::string & refusal) const;
  double unit_rate() const;

  static GstFlowReturn on_packet_sample(GstAppSink * sink, gpointer self);
  static GstPadProbeReturn on_parsed_unit(GstPad * pad, GstPadProbeInfo * info, gpointer self);
  static GstPadProbeReturn on_decoded_frame(GstPad * pad, GstPadProbeInfo * info, gpointer self);
  static GstPadProbeReturn on_record_unit(GstPad * pad, GstPadProbeInfo * info, gpointer self);

  const std::string gst_pipeline_;
  PipelineOptions options_;
  const std::string camera_topic_;
  const std::string encoding_;
  const int internal_retries_;
  const double stall_deadline_s_;
  const double frame_timeout_s_;
  // The series a bare record start writes: the start parameters.
  const RecordTarget start_target_;
  const std::string control_socket_;
  const bool ros_;
  LogSink log_;
  Hooks hooks_;

  std::atomic<double> max_fps_;
  std::atomic<int64_t> record_min_free_mb_;
  std::atomic<int64_t> record_dir_max_mb_;
  mutable std::mutex snapshot_dir_mutex_;
  std::string snapshot_dir_;

  // Guards the pending_ members and the record state the control socket reports.
  mutable std::mutex mutex_;
  std::vector<Sink> pending_sinks_;
  bool pending_record_{false};
  RecordTarget pending_target_;
  // dir/base of the series being written, '' while none runs.
  std::string active_stem_;
  bool sinks_changed_{false};
  uint64_t record_seq_{0};
  std::string record_stop_;
  std::atomic<bool> restart_requested_{false};

  std::thread gst_thread_;
  std::atomic<bool> running_{true};
  bool hardware_available_{false};
  std::atomic<bool> hardware_active_{false};
  std::atomic<uint64_t> attempt_units_{0};
  std::atomic<uint64_t> attempt_decoded_{0};
  std::atomic<uint64_t> total_units_{0};
  std::atomic<uint64_t> total_decoded_{0};
  std::atomic<uint64_t> total_frames_{0};
  std::atomic<bool> caps_read_{false};
  std::atomic<int> width_{0};
  std::atomic<int> height_{0};
  std::atomic<double> fps_{0.0};
  // Access units per second over the last window, and when that window closed.
  std::atomic<double> unit_rate_{0.0};
  std::atomic<int64_t> unit_rate_at_ns_{0};
  // Parser streaming thread only.
  int64_t rate_window_start_ns_{0};
  uint64_t rate_window_units_{0};
  std::atomic<bool> record_keyframe_{false};
  // Steady clock of the first record branch unit of this open, 0 before it.
  std::atomic<int64_t> record_first_unit_ns_{0};
  // Decoder streaming thread only, reset before each open.
  int64_t frame_due_ns_{0};
  // Record branch streaming thread only, reset before each open.
  RecordGate record_gate_;

  // Pipeline thread only.
  uint64_t opens_{0};
  std::string active_encoding_;
  bool record_logged_{false};
  std::chrono::steady_clock::time_point record_space_checked_;
  // The series the open pipeline writes, base filled.
  RecordTarget rec_;
  // Bytes under the media folder other than this attempt's segments, from the last full scan.
  std::optional<uint64_t> cap_other_bytes_;
  std::chrono::steady_clock::time_point cap_scanned_;
  // Index of the segment open when the cap was reached, -1 while within the cap or with segment_s 0.
  int cap_reached_index_{-1};

  std::mutex snapshot_mutex_;
  GstSample * last_frame_{nullptr};
  std::unique_ptr<ControlServer> control_;
};

}  // namespace skydroid_cam_video
