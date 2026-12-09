#include "skydroid_cam_video/stream_core.hpp"

#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <unistd.h>

namespace skydroid_cam_video
{

namespace
{

// A crash skips close_pipeline, so rtspsrc never sends TEARDOWN and the camera keeps the session open.
std::atomic<GstElement *> g_active_pipeline{nullptr};

void release_camera_on_fatal(int sig)
{
  std::signal(sig, SIG_DFL);
  alarm(2);  // SIGALRM terminates the process if the teardown stalls
  GstElement * p = g_active_pipeline.exchange(nullptr);
  if (p) {
    gst_element_set_state(p, GST_STATE_NULL);
  }
  std::raise(sig);
}

// Streaming this long clears the internal retry budget: repeated failures escalate to the manager.
constexpr auto kRetryResetAfter = std::chrono::seconds(60);
constexpr GstClockTime kPullTimeout = 250 * GST_MSECOND;
constexpr GstClockTime kDrainTimeout = GST_SECOND;
constexpr auto kRecordSpaceCheck = std::chrono::seconds(5);
// splitmuxsink opens no file before the first key frame; 10 s exceeds a key frame interval of 255 frames at 30 fps.
constexpr auto kRecordKeyTimeout = std::chrono::seconds(10);
static_assert(kNoTime == GST_CLOCK_TIME_NONE, "record_gate marks an absent timestamp as GStreamer does");
// Between full scans the cap adds only this node's growing segments; a rescan includes the files of other writers.
constexpr auto kRecordCapRescan = std::chrono::seconds(60);
constexpr int64_t kRateWindowNs = 5000000000LL;

std::string sinks_text(const std::vector<Sink> & sinks)
{
  if (sinks.empty()) {
    return "none";
  }
  std::string out;
  for (const auto & s : sinks) {
    out += (out.empty() ? "" : ", ") + std::string("udp://") + s.host + ":" + std::to_string(s.port);
  }
  return out;
}

std::string local_stamp(std::time_t t)
{
  std::tm tm{};
  localtime_r(&t, &tm);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm);
  return stamp;
}

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string reply(bool ok, const std::string & message)
{
  return format("{\"ok\":%s,\"message\":%s}", ok ? "true" : "false", json_string(message).c_str());
}

bool add_probe(GstElement * pipeline, const char * name, GstPadProbeCallback probe, gpointer self)
{
  GstElement * element = gst_bin_get_by_name(GST_BIN(pipeline), name);
  if (!element) {
    return false;
  }
  GstPad * pad = gst_element_get_static_pad(element, "src");
  gst_pad_add_probe(pad, GST_PAD_PROBE_TYPE_BUFFER, probe, self, nullptr);
  gst_object_unref(pad);
  gst_object_unref(element);
  return true;
}

RecordTarget start_target(const NodeConfig & c)
{
  RecordTarget t;
  t.dir = c.record_dir;
  if (!c.record_stem.empty()) {
    const std::filesystem::path stem(c.record_stem);
    t.dir = stem.parent_path().string();
    t.base = stem.filename().string();
  }
  t.cap_dir = c.record_cap_dir;
  t.segment_s = c.options.record.segment_s;
  t.format = c.options.record.format;
  return t;
}

}  // namespace

std::string format(const char * fmt, ...)
{
  va_list args;
  va_start(args, fmt);
  va_list copy;
  va_copy(copy, args);
  const int n = std::vsnprintf(nullptr, 0, fmt, copy);
  va_end(copy);
  std::string out(n > 0 ? static_cast<size_t>(n) : 0, '\0');
  if (n > 0) {
    std::vsnprintf(out.data(), out.size() + 1, fmt, args);
  }
  va_end(args);
  return out;
}

std::string media_root()
{
  const char * home = std::getenv("HOME");
  return std::string(home && *home ? home : "/tmp") + "/skydroid_media";
}

bool hardware_decoder_present()
{
  GstElementFactory * decoder = gst_element_factory_find("nvv4l2decoder");
  GstElementFactory * converter = gst_element_factory_find("nvvidconv");
  // GST_PLUGIN_FEATURE_RANK=nvv4l2decoder:NONE sets the rank to none and so selects the software decoder.
  const bool present = decoder && converter &&
    gst_plugin_feature_get_rank(GST_PLUGIN_FEATURE(decoder)) > GST_RANK_NONE;
  if (decoder) {gst_object_unref(decoder);}
  if (converter) {gst_object_unref(converter);}
  return present;
}

StreamCore::StreamCore(const NodeConfig & c, bool ros, LogSink log_sink, Hooks hooks)
: gst_pipeline_(c.gst_pipeline), options_(c.options), camera_topic_(c.camera_topic), encoding_(c.encoding),
  internal_retries_(c.internal_retries), stall_deadline_s_(c.stall_deadline_s), frame_timeout_s_(c.frame_timeout_s),
  start_target_(start_target(c)), control_socket_(c.control_socket), ros_(ros),
  log_(std::move(log_sink)), hooks_(std::move(hooks)), max_fps_(c.max_fps),
  record_min_free_mb_(c.record_min_free_mb), record_dir_max_mb_(c.record_dir_max_mb), snapshot_dir_(c.snapshot_dir)
{
  if (gst_pipeline_.empty() && options_.decode) {
    hardware_available_ = hardware_decoder_present();
    if (!hardware_available_) {
      log(LogLevel::Info, "Decoder software, hardware decoder absent");
    }
  }
  hardware_active_ = hardware_available_;
  pending_sinks_ = options_.sinks;
  pending_target_ = start_target_;
  if (c.record) {
    const std::string refusal = record_refusal();
    if (refusal.empty()) {
      pending_record_ = true;
      record_seq_ = 1;
    } else {
      log(LogLevel::Error, refusal);
      record_stop_ = refusal;
    }
  }
}

StreamCore::~StreamCore()
{
  stop();
}

void StreamCore::log(LogLevel level, const std::string & text) const
{
  if (log_) {
    log_(level, text);
  }
}

void StreamCore::start()
{
  if (!control_socket_.empty()) {
    try {
      control_ = std::make_unique<ControlServer>(control_socket_,
          [this](const std::string & line) {return control(line);});
    } catch (const std::runtime_error & e) {
      throw std::invalid_argument(std::string(e.what()) + ". Restart the stream.");
    }
  }
  for (int s : {SIGSEGV, SIGABRT, SIGBUS, SIGFPE}) {
    std::signal(s, release_camera_on_fatal);
  }
  gst_thread_ = std::thread(&StreamCore::run_pipeline, this);
}

void StreamCore::stop()
{
  if (control_) {
    control_->stop();
  }
  running_ = false;
  if (gst_thread_.joinable()) {
    gst_thread_.join();
  }
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  if (last_frame_) {
    gst_sample_unref(last_frame_);
    last_frame_ = nullptr;
  }
}

std::string StreamCore::apply(const RuntimeChange & ch)
{
  if (ch.sinks) {
    if (!gst_pipeline_.empty()) {
      return "sinks  unused with gst_pipeline set. Add the sink to gst_pipeline.";
    }
    if (!options_.decode && !options_.packets && ch.sinks->empty()) {
      return ros_ ? kNoOutput : kNoOutputWithoutRos;
    }
  }
  const int64_t previous_min = record_min_free_mb_;
  const int64_t previous_max = record_dir_max_mb_;
  if (ch.min_free_mb) {
    record_min_free_mb_ = *ch.min_free_mb;
  }
  if (ch.dir_max_mb) {
    record_dir_max_mb_ = *ch.dir_max_mb;
  }
  // The refusal gates a start only; a running recording ends at its own space and cap checks.
  if (ch.record && *ch.record && !recording()) {
    const std::string refusal = record_refusal();
    if (!refusal.empty()) {
      record_min_free_mb_ = previous_min;
      record_dir_max_mb_ = previous_max;
      return refusal;
    }
  }
  if (ch.snapshot_dir) {
    std::lock_guard<std::mutex> lock(snapshot_dir_mutex_);
    snapshot_dir_ = *ch.snapshot_dir;
  }
  if (ch.max_fps) {
    max_fps_ = *ch.max_fps;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (ch.sinks) {
    pending_sinks_ = *ch.sinks;
    sinks_changed_ = true;
    restart_requested_ = true;
  }
  if (ch.record && *ch.record != pending_record_) {
    pending_record_ = *ch.record;
    restart_requested_ = true;
    if (pending_record_) {
      record_seq_++;
      record_stop_.clear();
    }
  }
  return "";
}

bool StreamCore::recording() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_record_;
}

std::pair<bool, std::string> StreamCore::record(bool on)
{
  if (hooks_.record_request) {
    return hooks_.record_request(on);
  }
  RuntimeChange change;
  change.record = on;
  const std::string refusal = apply(change);
  if (!refusal.empty()) {
    return {false, refusal};
  }
  return {true, on ? "Record host  " + record_dir() : "Record host  off"};
}

std::string StreamCore::record_dir() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_target_.dir;
}

std::string StreamCore::stage_record(const ControlRequest & r)
{
  if (!r.value) {
    return "";
  }
  RecordTarget t = start_target_;
  if (r.stem) {
    std::string stem;
    try {
      stem = parse_record_dir(*r.stem);
    } catch (const std::invalid_argument &) {
      return "record_host refused - stem '" + *r.stem + "' not an absolute path. Send an absolute stem.";
    }
    const std::filesystem::path path(stem);
    t.dir = path.parent_path().string();
    t.base = path.filename().string();
  }
  if (r.cap_dir) {
    try {
      t.cap_dir = parse_record_dir(*r.cap_dir);
    } catch (const std::invalid_argument &) {
      return "record_host refused - cap_dir '" + *r.cap_dir + "' not an absolute path. Send an absolute cap_dir.";
    }
  }
  if (!path_within(t.dir, t.cap_dir)) {
    return "record_host refused - " + t.dir + " outside the media folder " + t.cap_dir +
           ". Send a stem inside cap_dir.";
  }
  if (r.segment_s) {
    try {
      t.segment_s = parse_record_segment_s(*r.segment_s);
    } catch (const std::invalid_argument &) {
      return "record_host refused - segment_s " + std::to_string(*r.segment_s) + " not 0 to 3600 s. Send segment_s 0 to 3600.";
    }
  }
  if (r.format) {
    try {
      t.format = parse_record_format(*r.format);
    } catch (const std::invalid_argument &) {
      return "record_host refused - format " + *r.format + " not mp4 or mkv. Send format mp4 or mkv.";
    }
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // A start while recording keeps the series that runs.
    if (pending_record_) {
      return "";
    }
    pending_target_ = t;
  }
  if (r.min_free_mb) {
    record_min_free_mb_ = *r.min_free_mb;
  }
  if (r.max_mb) {
    record_dir_max_mb_ = *r.max_mb;
  }
  return "";
}

std::optional<PhotoTarget> StreamCore::photo_target(const ControlRequest & r, std::string & refusal) const
{
  if (!r.path) {
    return std::nullopt;
  }
  PhotoTarget t;
  const std::string & path = *r.path;
  const std::string tail = ".jpg";
  if (path.empty() || path.front() != '/' || path.size() <= tail.size() ||
    path.compare(path.size() - tail.size(), tail.size(), tail) != 0)
  {
    refusal = "snapshot refused - path '" + path + "' not an absolute .jpg path. Send an absolute .jpg path.";
    return std::nullopt;
  }
  t.path = path;
  t.cap_dir = r.cap_dir ? *r.cap_dir : start_target_.cap_dir;
  t.min_free_mb = r.min_free_mb ? *r.min_free_mb : record_min_free_mb_.load();
  t.max_mb = r.max_mb ? *r.max_mb : record_dir_max_mb_.load();
  return t;
}

double StreamCore::unit_rate() const
{
  // A window that closed two windows ago has had no unit since: the stream delivers none.
  return steady_ns() - unit_rate_at_ns_.load() > 2 * kRateWindowNs ? 0.0 : unit_rate_.load();
}

void StreamCore::stop_recording(const std::string & line)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    record_stop_ = line;
    if (!pending_record_) {
      return;
    }
    pending_record_ = false;
    restart_requested_ = true;
  }
  if (hooks_.record_stopped) {
    hooks_.record_stopped();
  }
}

std::string StreamCore::status_json() const
{
  bool record = false;
  uint64_t seq = 0;
  std::string stop;
  std::string dir;
  std::string stem;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    record = pending_record_;
    seq = record_seq_;
    stop = record_stop_;
    dir = pending_target_.dir;
    stem = record ? active_stem_ : "";
  }
  const char * decoder = !options_.decode || !gst_pipeline_.empty() ? "none" :
    (hardware_active_ ? "hardware" : "software");
  return format("{\"ok\":true,\"units\":%llu,\"decoded\":%llu,\"frames\":%llu,\"record_host\":%s,"
           "\"record_seq\":%llu,\"record_dir\":%s,\"record_stem\":%s,\"record_stop\":%s,\"decoder\":\"%s\","
           "\"codec\":\"%s\",\"width\":%d,\"height\":%d,\"fps\":%.3f,\"rate\":%.3f}",
           static_cast<unsigned long long>(total_units_.load()),
           static_cast<unsigned long long>(total_decoded_.load()),
           static_cast<unsigned long long>(total_frames_.load()), record ? "true" : "false",
           static_cast<unsigned long long>(seq), json_string(dir).c_str(), json_string(stem).c_str(),
           json_string(stop).c_str(), decoder, codec_name(options_.codec).c_str(), width_.load(), height_.load(),
           fps_.load(), unit_rate());
}

std::string StreamCore::control(const std::string & line)
{
  const ControlRequest request = parse_control_request(line);
  switch (request.op) {
    case ControlRequest::Op::Status:
      return status_json();
    case ControlRequest::Op::Record: {
        const int64_t previous_min = record_min_free_mb_;
        const int64_t previous_max = record_dir_max_mb_;
        const std::string refusal = stage_record(request);
        if (!refusal.empty()) {
          log(LogLevel::Warn, refusal);
          return reply(false, refusal);
        }
        const auto [ok, message] = record(request.value);
        if (!ok) {
          record_min_free_mb_ = previous_min;
          record_dir_max_mb_ = previous_max;
        }
        uint64_t seq = 0;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          seq = record_seq_;
        }
        return format("{\"ok\":%s,\"message\":%s,\"record_seq\":%llu}", ok ? "true" : "false",
                 json_string(message).c_str(), static_cast<unsigned long long>(seq));
      }
    case ControlRequest::Op::Snapshot: {
        std::string refusal;
        const auto target = photo_target(request, refusal);
        if (!refusal.empty()) {
          log(LogLevel::Warn, refusal);
          return reply(false, refusal);
        }
        const auto [ok, message] = snapshot(target);
        return reply(ok, message);
      }
    default:
      return reply(false, !request.error.empty() ? request.error :
               "control  request unknown. Send status, record_host true, record_host false or snapshot.");
  }
}

// Exit rather than return: a stream that never delivers never stalls, so the watchdog never fires.
[[noreturn]] void StreamCore::fail_and_exit()
{
  // The manager redirects stdio to a file, where an unflushed ERROR line is lost.
  std::fflush(nullptr);
  if (hooks_.before_exit) {
    hooks_.before_exit();
  }
  std::exit(EXIT_FAILURE);
}

std::string StreamCore::describe_pipeline()
{
  if (!gst_pipeline_.empty()) {
    return gst_pipeline_;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    options_.sinks = pending_sinks_;
    options_.record.enabled = pending_record_;
    rec_ = pending_target_;
  }
  options_.hardware = hardware_active_;
  if (options_.record.enabled) {
    if (rec_.base.empty()) {
      rec_.base = record_basename(camera_topic_, local_stamp(std::time(nullptr)));
    }
    options_.record.segment_s = rec_.segment_s;
    options_.record.format = rec_.format;
    std::error_code ec;
    std::filesystem::create_directories(rec_.dir, ec);
    options_.record.location = record_location(rec_.dir, rec_.base, options_.record.format);
    options_.record.start_index = next_record_index(rec_.dir, rec_.base, options_.record.format);
    cap_other_bytes_.reset();
    cap_reached_index_ = -1;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    active_stem_ = options_.record.enabled ? (std::filesystem::path(rec_.dir) / rec_.base).string() : "";
  }
  return build_pipeline(options_);
}

// Everything is torn down on any failure, so a false return leaves nothing to unref.
bool StreamCore::open_pipeline(const std::string & description, Attempt & a)
{
  GError * err = nullptr;
  GstElement * pipeline = gst_parse_launch(description.c_str(), &err);
  if (!pipeline || err) {
    log(LogLevel::Error, format("Pipeline  unparsable, %s. %s", err ? err->message : "unknown",
      gst_pipeline_.empty() ? "Check the GStreamer plugins on the host." : "Fix gst_pipeline."));
    if (err) {g_error_free(err);}
    if (pipeline) {gst_object_unref(pipeline);}
    return false;
  }

  a.pipeline = pipeline;
  if (gst_pipeline_.empty()) {
    if (options_.decode) {
      a.frames = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline), kFrameSink));
    }
    if (options_.packets) {
      a.packets = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline), kPacketSink));
    }
    add_probe(pipeline, kParser, &StreamCore::on_parsed_unit, this);
    a.decoder_probe = add_probe(pipeline, kDecoder, &StreamCore::on_decoded_frame, this);
    add_probe(pipeline, kRecordParser, &StreamCore::on_record_unit, this);
  } else {
    // Matched by type, so a pipeline string never has to name its appsink.
    GstIterator * it = gst_bin_iterate_sinks(GST_BIN(pipeline));
    GValue item = G_VALUE_INIT;
    while (gst_iterator_next(it, &item) == GST_ITERATOR_OK) {
      GstElement * el = GST_ELEMENT(g_value_get_object(&item));
      if (GST_IS_APP_SINK(el)) {
        a.frames = GST_APP_SINK(gst_object_ref(el));
        g_value_reset(&item);
        break;
      }
      g_value_reset(&item);
    }
    g_value_unset(&item);
    gst_iterator_free(it);
  }
  if (options_.decode && !a.frames) {
    log(LogLevel::Error, "gst_pipeline  no appsink. End gst_pipeline with appsink.");
    close_pipeline(a, false);
    return false;
  }

  // Drop the oldest rather than queue: a slow consumer must not accumulate latency.
  for (GstAppSink * sink : {a.frames, a.packets}) {
    if (sink) {
      gst_app_sink_set_max_buffers(sink, 4);
      gst_app_sink_set_drop(sink, TRUE);
    }
  }
  if (a.frames && a.packets) {
    gst_app_sink_set_emit_signals(a.packets, TRUE);
    g_signal_connect(a.packets, "new-sample", G_CALLBACK(&StreamCore::on_packet_sample), this);
  }

  attempt_units_ = 0;
  attempt_decoded_ = 0;
  caps_read_ = false;
  frame_due_ns_ = 0;
  record_keyframe_ = false;
  record_first_unit_ns_ = 0;
  record_gate_ = RecordGate{};
  if (gst_element_set_state(pipeline, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
    log(LogLevel::Error, format("Pipeline  start failed. %s",
      gst_pipeline_.empty() ? "Check url and the camera address." : "Check gst_pipeline."));
    close_pipeline(a, false);
    return false;
  }
  return true;
}

void StreamCore::close_pipeline(Attempt & a, bool drain)
{
  if (!a.pipeline) {
    return;
  }
  GstElement * registered = a.pipeline;
  g_active_pipeline.compare_exchange_strong(registered, nullptr);
  // splitmuxsink 1.20 aborts the process on EOS before its first key frame.
  if (drain && (!options_.record.enabled || record_keyframe_)) {
    // EOS first so every branch flushes; NULL then makes rtspsrc send TEARDOWN.
    gst_element_send_event(a.pipeline, gst_event_new_eos());
    GstBus * bus = gst_element_get_bus(a.pipeline);
    GstMessage * m = gst_bus_timed_pop_filtered(bus, kDrainTimeout,
        static_cast<GstMessageType>(GST_MESSAGE_EOS | GST_MESSAGE_ERROR));
    if (m) {gst_message_unref(m);}
    gst_object_unref(bus);
  }
  gst_element_set_state(a.pipeline, GST_STATE_NULL);
  if (a.frames) {gst_object_unref(a.frames);}
  if (a.packets) {gst_object_unref(a.packets);}
  gst_object_unref(a.pipeline);
  a = Attempt{};
}

void StreamCore::run_pipeline()
{
  int attempts_used = 0;
  bool fallback_used = false;
  Attempt a;
  const bool built = gst_pipeline_.empty();
  const auto exhausted = [this]() {
      log(LogLevel::Error, format("internal_retries  %d exhausted, exiting", internal_retries_));
      fail_and_exit();
    };

  while (running_) {
    if (restart_requested_.exchange(false)) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (sinks_changed_) {
        log(LogLevel::Info, format("sinks  %s", sinks_text(pending_sinks_).c_str()));
        sinks_changed_ = false;
      }
    }
    const std::string description = describe_pipeline();
    if (options_.record.enabled != record_logged_) {
      record_logged_ = options_.record.enabled;
      log(LogLevel::Info, format("Record host  %s", record_logged_ ? record_location(rec_.dir, rec_.base,
        options_.record.format).c_str() : "off"));
    }
    if (!open_pipeline(description, a)) {
      if (built && options_.decode && hardware_active_) {
        hardware_active_ = false;
        log(LogLevel::Warn, "Decoder software, hardware pipeline failed to open");
        // A different decoder, not a reopen of the failed one.
        fallback_used = true;
        continue;
      }
      if (attempts_used++ < internal_retries_) {
        log(LogLevel::Warn, format("Open failed - internal reopen %d/%d", attempts_used, internal_retries_));
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        continue;
      }
      exhausted();
    }
    GstBus * bus = gst_element_get_bus(a.pipeline);
    opens_++;
    log(LogLevel::Info, format("Pipeline  open, %s", description.c_str()));
    if (built && options_.decode) {
      log(LogLevel::Info, format("Decoder: %s", hardware_active_ ? "hardware" : "software"));
    }
    g_active_pipeline.store(a.pipeline);

    GstAppSink * primary = a.frames ? a.frames : a.packets;
    active_encoding_.clear();
    bool caps_ready = false;
    bool stream_dead = false;
    bool bus_error = false;
    bool record_failed = false;
    bool restart = false;
    uint64_t seen = 0;
    const auto stream_start = std::chrono::steady_clock::now();
    auto last_sample = stream_start;
    bool have_sample = false;
    record_space_checked_ = stream_start;

    while (running_) {
      // The bus reports a hard failure in milliseconds; the pull counter takes the full drain.
      GstMessage * m = gst_bus_timed_pop_filtered(bus, primary ? 0 : kPullTimeout,
          static_cast<GstMessageType>(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
      if (m) {
        if (GST_MESSAGE_TYPE(m) == GST_MESSAGE_ERROR) {
          GError * berr = nullptr;
          gchar * dbg = nullptr;
          gst_message_parse_error(m, &berr, &dbg);
          record_failed = from_record_branch(a.pipeline, GST_MESSAGE_SRC(m));
          std::string reason = berr ? berr->message : "unknown";
          if (!reason.empty() && reason.back() == '.') {
            reason.pop_back();
          }
          if (record_failed) {
            const std::string line = format("Record host  stopped, %s. Record again to resume.", reason.c_str());
            log(LogLevel::Error, line);
            // The stream is intact: restart without the record branch instead of counting a reopen.
            stop_recording(line);
          } else {
            log(LogLevel::Error, format("Pipeline  bus error, %s, %s", reason.c_str(), dbg ? dbg : "-"));
          }
          if (berr) {g_error_free(berr);}
          g_free(dbg);
          bus_error = true;
        } else {
          log(LogLevel::Warn, "Pipeline EOS.");
        }
        gst_message_unref(m);
        if (record_failed) {
          restart = true;
        } else {
          stream_dead = true;
        }
        break;
      }
      check_record_space();
      const int64_t first_unit_ns = record_first_unit_ns_;
      if (options_.record.enabled && !record_keyframe_ && first_unit_ns != 0 &&
        std::chrono::nanoseconds(steady_ns() - first_unit_ns) > kRecordKeyTimeout)
      {
        const std::string line = format("Record host  stopped, no key frame in %lld s. Record again to resume.",
            static_cast<long long>(kRecordKeyTimeout.count()));
        log(LogLevel::Error, line);
        stop_recording(line);
      }
      if (restart_requested_) {
        restart = true;
        break;
      }

      bool pulled = false;
      if (primary) {
        GstSample * sample = gst_app_sink_try_pull_sample(primary, kPullTimeout);
        if (sample) {
          if (primary == a.frames) {
            GstCaps * caps = gst_sample_get_caps(sample);
            if (!caps_ready && caps) {
              GstVideoInfo vinfo;
              if (!gst_video_info_from_caps(&vinfo, caps)) {
                gchar * caps_str = gst_caps_to_string(caps);
                log(LogLevel::Error, format("appsink caps  %s, expected raw video. %s", caps_str,
                  gst_pipeline_.empty() ? "Set output_encoding." : "End gst_pipeline with raw video."));
                g_free(caps_str);
                gst_sample_unref(sample);
                gst_object_unref(bus);
                close_pipeline(a, false);
                fail_and_exit();
              }
              active_encoding_ = encoding_.empty() ? ros_encoding(GST_VIDEO_INFO_NAME(&vinfo)) : encoding_;
              if (active_encoding_.empty()) {
                log(LogLevel::Warn, format("image_raw  encoding empty, gst format %s has no ROS encoding. "
                  "Set encoding.", GST_VIDEO_INFO_NAME(&vinfo)));
              } else {
                log(LogLevel::Info, format("image_raw  %dx%d %s, encoding %s",
                  GST_VIDEO_INFO_WIDTH(&vinfo), GST_VIDEO_INFO_HEIGHT(&vinfo),
                  GST_VIDEO_INFO_NAME(&vinfo), active_encoding_.c_str()));
              }
              caps_ready = true;
            }
            pulled = handle_frame(sample, GST_ELEMENT(a.frames));
          } else {
            pulled = true;
            handle_packet(sample, GST_ELEMENT(a.packets));
          }
          gst_sample_unref(sample);
        }
      }

      // Progress is a decoded frame while decoding, counted before the rate cap drops it, else a parsed unit.
      bool got = pulled;
      if (a.decoder_probe || !a.frames) {
        const uint64_t count = a.decoder_probe ? attempt_decoded_.load() : attempt_units_.load();
        got = count != seen;
        seen = count;
      }
      const auto now = std::chrono::steady_clock::now();
      if (!got) {
        // try_pull blocks for its full timeout, so only a wall-clock deadline measures a stall.
        const double deadline = have_sample ? stall_deadline_s_ : frame_timeout_s_;
        const auto quiet = now - last_sample;
        if (quiet > std::chrono::duration<double>(deadline)) {
          log(LogLevel::Error, format("Pipeline  stalled, no sample for %.1f s, deadline %.1f s",
            std::chrono::duration<double>(quiet).count(), deadline));
          stream_dead = true;
          break;
        }
        continue;
      }
      last_sample = now;
      have_sample = true;
      if (attempts_used > 0 && now - stream_start > kRetryResetAfter) {
        attempts_used = 0;
      }
    }

    gst_object_unref(bus);
    if (bus_error && !record_failed && options_.record.enabled && record_keyframe_) {
      finalize_record(a);
    }
    close_pipeline(a, !bus_error);
    {
      // A frame from a closed attempt is stale: the snapshot is refused until the reopen decodes.
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      if (last_frame_) {
        gst_sample_unref(last_frame_);
        last_frame_ = nullptr;
      }
    }

    if (!running_) {
      return;
    }
    if (restart) {
      continue;
    }
    // Only a hardware attempt is judged, so a software fallback remains for the process lifetime.
    if (built && options_.decode && hardware_active_) {
      const bool next = next_attempt_hardware(hardware_available_, attempt_decoded_ > 0, attempt_units_ > 0);
      hardware_active_ = next;
      if (!next) {
        log(LogLevel::Warn, "Decoder software, hardware decoder produced no frame");
        if (!fallback_used) {
          fallback_used = true;
          continue;
        }
      }
    }
    if (stream_dead && attempts_used++ < internal_retries_) {
      // Outputs persist across the reopen; the settle lets the device release before re-acquire.
      log(LogLevel::Warn, format("Stream lost - internal reopen %d/%d", attempts_used, internal_retries_));
      for (int i = 0; i < 10 && running_; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      continue;
    }
    exhausted();
  }
}

bool StreamCore::handle_frame(GstSample * sample, GstElement * sink)
{
  GstBuffer * buffer = gst_sample_get_buffer(sample);
  GstCaps * caps = gst_sample_get_caps(sample);
  FrameInfo frame;
  if (!buffer || !caps || !gst_video_info_from_caps(&frame.info, caps)) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (last_frame_) {gst_sample_unref(last_frame_);}
    last_frame_ = gst_sample_ref(sample);
  }
  total_frames_++;
  frame.encoding = active_encoding_;
  frame.open = opens_;
  if (hooks_.frame) {
    hooks_.frame(sample, sink, frame);
  }
  return true;
}

void StreamCore::handle_packet(GstSample * sample, GstElement * sink)
{
  if (running_ && hooks_.packet) {
    hooks_.packet(sample, sink);
  }
}

GstFlowReturn StreamCore::on_packet_sample(GstAppSink * sink, gpointer self)
{
  GstSample * sample = gst_app_sink_pull_sample(sink);
  if (sample) {
    static_cast<StreamCore *>(self)->handle_packet(sample, GST_ELEMENT(sink));
    gst_sample_unref(sample);
  }
  return GST_FLOW_OK;
}

void StreamCore::read_stream_caps(GstPad * pad)
{
  GstCaps * caps = gst_pad_get_current_caps(pad);
  if (!caps) {
    return;
  }
  const GstStructure * s = gst_caps_get_structure(caps, 0);
  int width = 0;
  int height = 0;
  int num = 0;
  int den = 0;
  if (s && gst_structure_get_int(s, "width", &width) && gst_structure_get_int(s, "height", &height)) {
    width_ = width;
    height_ = height;
  }
  if (s && gst_structure_get_fraction(s, "framerate", &num, &den) && den > 0) {
    fps_ = static_cast<double>(num) / den;
  }
  gst_caps_unref(caps);
}

GstPadProbeReturn StreamCore::on_parsed_unit(GstPad * pad, GstPadProbeInfo *, gpointer self)
{
  auto * core = static_cast<StreamCore *>(self);
  core->attempt_units_++;
  core->total_units_++;
  const int64_t now = steady_ns();
  if (core->rate_window_start_ns_ == 0 || now - core->rate_window_start_ns_ > 2 * kRateWindowNs) {
    core->rate_window_start_ns_ = now;
    core->rate_window_units_ = 0;
  }
  core->rate_window_units_++;
  if (now - core->rate_window_start_ns_ >= kRateWindowNs) {
    core->unit_rate_ = static_cast<double>(core->rate_window_units_ - 1) * 1e9 /
      static_cast<double>(now - core->rate_window_start_ns_);
    core->unit_rate_at_ns_ = now;
    core->rate_window_start_ns_ = now;
    core->rate_window_units_ = 1;
  }
  if (!core->caps_read_.exchange(true)) {
    core->read_stream_caps(pad);
  }
  return GST_PAD_PROBE_OK;
}

GstPadProbeReturn StreamCore::on_decoded_frame(GstPad *, GstPadProbeInfo *, gpointer self)
{
  auto * core = static_cast<StreamCore *>(self);
  core->attempt_decoded_++;
  core->total_decoded_++;
  // Dropped ahead of the conversion, so a capped stream spends no conversion on the frames it skips.
  return frame_due(core->frame_due_ns_, steady_ns(), core->max_fps_) ? GST_PAD_PROBE_OK : GST_PAD_PROBE_DROP;
}

GstPadProbeReturn StreamCore::on_record_unit(GstPad *, GstPadProbeInfo * info, gpointer self)
{
  auto * core = static_cast<StreamCore *>(self);
  GstBuffer * buffer = GST_PAD_PROBE_INFO_BUFFER(info);
  if (!buffer) {
    return GST_PAD_PROBE_OK;
  }
  if (core->record_first_unit_ns_ == 0) {
    core->record_first_unit_ns_ = steady_ns();
  }
  RecordUnit unit;
  unit.pts = GST_BUFFER_PTS(buffer);
  unit.dts = GST_BUFFER_DTS(buffer);
  unit.delta = GST_BUFFER_FLAG_IS_SET(buffer, GST_BUFFER_FLAG_DELTA_UNIT);
  GstMapInfo map;
  if (gst_buffer_map(buffer, &map, GST_MAP_READ)) {
    unit.picture = carries_picture(map.data, map.size, core->options_.codec);
    gst_buffer_unmap(buffer, &map);
  }
  if (!record_gate(core->record_gate_, unit)) {
    return GST_PAD_PROBE_DROP;
  }
  if (unit.pts != GST_BUFFER_PTS(buffer) || unit.dts != GST_BUFFER_DTS(buffer)) {
    buffer = gst_buffer_make_writable(buffer);
    GST_BUFFER_PTS(buffer) = unit.pts;
    GST_BUFFER_DTS(buffer) = unit.dts;
    GST_PAD_PROBE_INFO_DATA(info) = buffer;
  }
  core->record_keyframe_ = true;
  return GST_PAD_PROBE_OK;
}

bool StreamCore::from_record_branch(GstElement * pipeline, GstObject * source) const
{
  if (!options_.record.enabled || !source) {
    return false;
  }
  bool found = false;
  for (const char * name : {kRecordParser, kRecordSink}) {
    GstElement * el = gst_bin_get_by_name(GST_BIN(pipeline), name);
    if (!el) {
      continue;
    }
    found = found || source == GST_OBJECT(el) || gst_object_has_as_ancestor(source, GST_OBJECT(el));
    gst_object_unref(el);
  }
  return found;
}

void StreamCore::finalize_record(Attempt & a)
{
  GstElement * parser = gst_bin_get_by_name(GST_BIN(a.pipeline), kRecordParser);
  if (!parser) {
    return;
  }
  GstPad * parser_sink = gst_element_get_static_pad(parser, "sink");
  GstPad * queue_src = gst_pad_get_peer(parser_sink);
  GstElement * queue = queue_src ? gst_pad_get_parent_element(queue_src) : nullptr;
  // EOS at the branch queue keeps the order behind the buffers it still contains.
  GstPad * target = queue ? gst_element_get_static_pad(queue, "sink") : GST_PAD(gst_object_ref(parser_sink));
  gst_pad_send_event(target, gst_event_new_eos());
  GstBus * bus = gst_element_get_bus(a.pipeline);
  const GstClockTime deadline = g_get_monotonic_time() * GST_USECOND + kDrainTimeout;
  bool closed = false;
  for (GstClockTime now = g_get_monotonic_time() * GST_USECOND; !closed && now < deadline;
    now = g_get_monotonic_time() * GST_USECOND)
  {
    GstMessage * m = gst_bus_timed_pop_filtered(bus, deadline - now,
        static_cast<GstMessageType>(GST_MESSAGE_ELEMENT | GST_MESSAGE_ERROR));
    if (!m) {
      break;
    }
    const GstStructure * st = gst_message_get_structure(m);
    closed = (GST_MESSAGE_TYPE(m) == GST_MESSAGE_ELEMENT && st &&
      gst_structure_has_name(st, "splitmuxsink-fragment-closed")) ||
      (GST_MESSAGE_TYPE(m) == GST_MESSAGE_ERROR && from_record_branch(a.pipeline, GST_MESSAGE_SRC(m)));
    gst_message_unref(m);
  }
  gst_object_unref(bus);
  gst_object_unref(target);
  if (queue) {gst_object_unref(queue);}
  if (queue_src) {gst_object_unref(queue_src);}
  gst_object_unref(parser_sink);
  gst_object_unref(parser);
}

std::string StreamCore::snapshot_directory() const
{
  std::lock_guard<std::mutex> lock(snapshot_dir_mutex_);
  return snapshot_dir_.empty() ? media_root() + "/" + topic_camera(camera_topic_) + "/pictures" : snapshot_dir_;
}

std::string StreamCore::record_refusal() const
{
  if (!gst_pipeline_.empty()) {
    return "record_host refused - custom pipeline set. Remove the custom pipeline to record.";
  }
  RecordTarget t;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    t = pending_target_;
  }
  std::error_code ec;
  std::filesystem::create_directories(t.dir, ec);
  if (!std::filesystem::is_directory(t.dir, ec) || access(t.dir.c_str(), W_OK) != 0) {
    return "record_host refused - " + t.dir + " not writable. Choose a writable media folder.";
  }
  const auto free_mb = free_megabytes(t.dir);
  if (!free_mb) {
    return "record_host refused - " + t.dir + " free space unreadable. Choose a media folder on a local disk.";
  }
  if (!record_space_ok(*free_mb, record_min_free_mb_)) {
    return "record_host refused - " + t.dir + " free " + std::to_string(*free_mb) +
           " MB, minimum free space " + std::to_string(record_min_free_mb_) +
           " MB. Free disk space or choose a media folder on another disk.";
  }
  const int64_t max_mb = record_dir_max_mb_;
  if (max_mb > 0) {
    const auto used = folder_bytes(t.cap_dir);
    if (!used) {
      return "record_host refused - " + t.cap_dir +
             " size unreadable. Set the size cap to 0 or choose a readable media folder.";
    }
    if (!record_cap_ok(*used, max_mb)) {
      return "record_host refused - " + t.cap_dir + " used " +
             std::to_string(*used / kBytesPerMb) + " MB, size cap " +
             std::to_string(max_mb) + " MB. Delete files on the Media page.";
    }
  }
  return "";
}

void StreamCore::check_record_space()
{
  if (!options_.record.enabled) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (now - record_space_checked_ < kRecordSpaceCheck) {
    return;
  }
  record_space_checked_ = now;
  const auto free_mb = free_megabytes(rec_.dir);
  const int64_t min_free_mb = record_min_free_mb_;
  if (!free_mb) {
    const std::string line = format("Record host  stopped, %s free space unreadable. Choose a media folder "
        "on a local disk, then record again.", rec_.dir.c_str());
    log(LogLevel::Error, line);
    stop_recording(line);
    return;
  }
  if (record_space_ok(*free_mb, min_free_mb)) {
    check_record_cap(now);
    return;
  }
  const std::string line = format(
    "Record host  stopped, %s free %llu MB, minimum free space %lld MB. Free disk space, then record "
    "again.", rec_.dir.c_str(), static_cast<unsigned long long>(*free_mb),
    static_cast<long long>(min_free_mb));
  log(LogLevel::Error, line);
  stop_recording(line);
}

void StreamCore::check_record_cap(std::chrono::steady_clock::time_point now)
{
  const int64_t max_mb = record_dir_max_mb_;
  if (max_mb <= 0) {
    cap_other_bytes_.reset();
    cap_reached_index_ = -1;
    return;
  }
  const int first = options_.record.start_index;
  const bool rescan = !cap_other_bytes_ || now - cap_scanned_ >= kRecordCapRescan;
  const auto total = rescan ? folder_bytes(rec_.cap_dir) : std::optional<uint64_t>(0);
  if (!total && !cap_other_bytes_) {
    const std::string line = format("Record host  stopped, %s size unreadable. Set the size cap to 0, "
        "then record again.", rec_.cap_dir.c_str());
    log(LogLevel::Error, line);
    stop_recording(line);
    return;
  }
  const SegmentBytes own = segment_bytes(rec_.dir, rec_.base, options_.record.format, first);
  if (rescan) {
    if (total) {
      // The segments grow between the scan and their stat; the clamp keeps the base unsigned.
      cap_other_bytes_ = *total > own.bytes ? *total - own.bytes : 0;
    }
    cap_scanned_ = now;
  }
  const uint64_t used = *cap_other_bytes_ + own.bytes;
  if (!total) {
    // A failed rescan keeps the last scan until the next one, so this line repeats at most once per rescan.
    log(LogLevel::Warn, format("Record host  %s size unreadable, used %llu MB from the last scan, size cap %lld MB",
      rec_.cap_dir.c_str(), static_cast<unsigned long long>(used / kBytesPerMb), static_cast<long long>(max_mb)));
  }
  if (!record_cap_stop(used, max_mb, own, first, options_.record.segment_s, cap_reached_index_)) {
    return;
  }
  const std::string line = format(
    "Record host  stopped, %s used %llu MB, size cap %lld MB. Delete files on the Media page, "
    "then record again.", rec_.cap_dir.c_str(),
    static_cast<unsigned long long>(used / kBytesPerMb), static_cast<long long>(max_mb));
  log(LogLevel::Error, line);
  stop_recording(line);
}

std::pair<bool, std::string> StreamCore::snapshot(const std::optional<PhotoTarget> & target)
{
  const auto refuse = [this](const std::string & message) {
      log(LogLevel::Warn, message);
      return std::pair<bool, std::string>{false, message};
    };
  if (!options_.decode) {
    return refuse("snapshot refused - no decoder, the stream publishes no images. "
             "Turn Raw images or Compressed images on for this stream.");
  }
  GstSample * frame = nullptr;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    if (last_frame_) {frame = gst_sample_ref(last_frame_);}
  }
  if (!frame) {
    return refuse("snapshot refused - no decoded frame yet. Retry once the stream is up.");
  }

  namespace fs = std::filesystem;
  PhotoSpace space;
  std::error_code ec;
  if (target) {
    if (fs::exists(target->path, ec)) {
      gst_sample_unref(frame);
      return refuse("snapshot refused - " + target->path + " exists. Take the photo again.");
    }
    space.dir = fs::path(target->path).parent_path().string();
    space.min_free_mb = target->min_free_mb;
    space.cap_dir = target->cap_dir;
    space.max_mb = target->max_mb;
  } else {
    space.dir = snapshot_directory();
    space.min_free_mb = record_min_free_mb_;
    space.cap_dir = start_target_.cap_dir;
    space.max_mb = record_dir_max_mb_;
  }
  fs::create_directories(space.dir, ec);
  space.writable = fs::is_directory(space.dir, ec) && access(space.dir.c_str(), W_OK) == 0;
  space.free_mb = free_megabytes(space.dir);
  if (photo_capped(space.dir, space.cap_dir, space.max_mb)) {
    space.cap_used_bytes = folder_bytes(space.cap_dir);
  }
  const std::string refusal = photo_refusal(space);
  if (!refusal.empty()) {
    gst_sample_unref(frame);
    return refuse(refusal);
  }

  // No width or height in the caps: the JPEG keeps the decoded frame size.
  GstCaps * jpeg = gst_caps_new_empty_simple("image/jpeg");
  GError * err = nullptr;
  GstSample * out = gst_video_convert_sample(frame, jpeg, 2 * GST_SECOND, &err);
  gst_caps_unref(jpeg);
  gst_sample_unref(frame);
  if (!out) {
    const std::string message = std::string("snapshot  JPEG conversion failed, ") + (err ? err->message : "unknown");
    log(LogLevel::Error, message);
    if (err) {g_error_free(err);}
    return {false, message};
  }

  const auto now = std::chrono::system_clock::now();
  const std::string stamp = local_stamp(std::chrono::system_clock::to_time_t(now));
  const int ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
      now.time_since_epoch()).count() % 1000);
  const fs::path path = target ? fs::path(target->path) :
    fs::path(space.dir) / photo_filename(camera_topic_, stamp, ms);
  // A reader listing .jpg files never finds a partial photo.
  const fs::path part = path.string() + ".part";

  GstBuffer * buffer = gst_sample_get_buffer(out);
  GstMapInfo map;
  bool written = false;
  if (buffer && gst_buffer_map(buffer, &map, GST_MAP_READ)) {
    {
      std::ofstream f(part, std::ios::binary);
      f.write(reinterpret_cast<const char *>(map.data), static_cast<std::streamsize>(map.size));
      f.close();
      written = !f.fail();
    }
    gst_buffer_unmap(buffer, &map);
  }
  gst_sample_unref(out);
  if (written) {
    fs::rename(part, path, ec);
    written = !ec;
  }
  if (!written) {
    fs::remove(part, ec);
    const std::string message = "snapshot  " + path.string() + " not written. Check " + space.dir + ".";
    log(LogLevel::Error, message);
    return {false, message};
  }
  log(LogLevel::Info, format("Snapshot  %s", path.c_str()));
  return {true, path.string()};
}

}  // namespace skydroid_cam_video
