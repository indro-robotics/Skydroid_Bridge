#include "skydroid_cam_video/parameters.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <utility>

#include "skydroid_cam_video/camera_model.hpp"

namespace skydroid_cam_video
{

const std::set<std::string> kStartOnly = {
  "gst_pipeline", "url", "stream_encoding", "rtsp_transport", "latency_ms", "output_encoding", "camera_topic",
  "frame_id", "camera_info_path", "encoding", "reliable", "internal_retries", "stall_deadline_s", "frame_timeout_s",
  "publish_raw", "publish_compressed", "publish_camera_info", "packets", "multicast_ttl", "hfov_deg", "vfov_deg",
  "zoom_topic", "record_dir", "record_stem", "record_cap_dir", "record_segment_s", "record_format", "control_socket"};

const char * const kNoOutput =
  "sinks  empty with publish_raw, publish_compressed and packets false. Set an output true, or add a sink.";
const char * const kNoOutputWithoutRos = "sinks  empty without ROS. Add a sink.";

namespace
{

std::string unquoted(const std::string & s)
{
  if (s.size() >= 2 && (s.front() == '\'' || s.front() == '"') && s.back() == s.front()) {
    return s.substr(1, s.size() - 2);
  }
  return s;
}

std::string trimmed(const std::string & s)
{
  const auto a = s.find_first_not_of(" \t");
  if (a == std::string::npos) {
    return "";
  }
  return s.substr(a, s.find_last_not_of(" \t") - a + 1);
}

}  // namespace

ArgvParameters::ArgvParameters(const std::vector<std::string> & args)
{
  for (size_t i = 0; i < args.size(); ++i) {
    const std::string & tok = args[i];
    const std::string pair = i + 1 < args.size() ? args[i + 1] : "";
    const auto at = pair.find(":=");
    if (tok != "-p" || at == std::string::npos || at == 0) {
      const std::string & bad = tok == "-p" && !pair.empty() ? pair : tok;
      throw std::invalid_argument("argument  '" + bad + "' unsupported, expected -p <name>:=<value>");
    }
    values_[pair.substr(0, at)] = pair.substr(at + 2);
    ++i;
  }
}

const std::string * ArgvParameters::find(const std::string & name)
{
  read_.insert(name);
  const auto it = values_.find(name);
  return it == values_.end() ? nullptr : &it->second;
}

std::string ArgvParameters::text(const std::string & name, const std::string & def)
{
  const std::string * v = find(name);
  return v ? unquoted(*v) : def;
}

bool ArgvParameters::flag(const std::string & name, bool def)
{
  const std::string * v = find(name);
  if (!v) {
    return def;
  }
  const std::string s = unquoted(*v);
  if (s == "true" || s == "True" || s == "TRUE") {
    return true;
  }
  if (s == "false" || s == "False" || s == "FALSE") {
    return false;
  }
  throw std::invalid_argument(name + "  '" + *v + "' unsupported, expected true or false");
}

int64_t ArgvParameters::integer(const std::string & name, int64_t def)
{
  const std::string * v = find(name);
  if (!v) {
    return def;
  }
  const std::string s = unquoted(*v);
  char * end = nullptr;
  errno = 0;
  const long long n = std::strtoll(s.c_str(), &end, 10);
  if (s.empty() || *end != '\0' || errno == ERANGE) {
    throw std::invalid_argument(name + "  '" + *v + "' unsupported, expected a whole number");
  }
  return n;
}

double ArgvParameters::real(const std::string & name, double def)
{
  const std::string * v = find(name);
  if (!v) {
    return def;
  }
  const std::string s = unquoted(*v);
  char * end = nullptr;
  const double x = std::strtod(s.c_str(), &end);
  if (s.empty() || *end != '\0' || !std::isfinite(x)) {
    throw std::invalid_argument(name + "  '" + *v + "' unsupported, expected a number");
  }
  return x;
}

std::vector<Sink> ArgvParameters::sinks(const std::string & name)
{
  const std::string * v = find(name);
  if (!v) {
    return {};
  }
  const std::string s = trimmed(*v);
  std::vector<std::string> urls;
  if (s.size() >= 2 && s.front() == '[' && s.back() == ']') {
    const std::string inner = s.substr(1, s.size() - 2);
    size_t start = 0;
    while (start <= inner.size()) {
      const auto comma = inner.find(',', start);
      const std::string item = unquoted(trimmed(inner.substr(start, comma == std::string::npos ?
        std::string::npos : comma - start)));
      if (!item.empty()) {
        urls.push_back(item);
      }
      if (comma == std::string::npos) {
        break;
      }
      start = comma + 1;
    }
  } else if (const std::string url = unquoted(s); !url.empty()) {
    urls.push_back(url);
  }
  return parse_sinks(urls);
}

void ArgvParameters::check_all_read() const
{
  for (const auto & [name, value] : values_) {
    if (!read_.count(name)) {
      throw std::invalid_argument(name + "  unknown parameter. Remove it or check the name.");
    }
  }
}

NodeConfig read_parameters(ParameterSource & p, bool ros, const std::string & media_root)
{
  NodeConfig c;
  c.gst_pipeline = p.text("gst_pipeline", "");
  const std::string url = p.text("url", "");
  c.options.codec = parse_codec(p.text("stream_encoding", "h264"));
  c.options.transport = parse_transport(p.text("rtsp_transport", "tcp"));
  const int64_t latency = p.integer("latency_ms", 0);
  c.options.output = parse_pixel_format(p.text("output_encoding", "bgr8"));
  c.camera_topic = p.text("camera_topic", "camera");
  c.frame_id = p.text("frame_id", "camera_frame");
  c.camera_info_path = p.text("camera_info_path", "");
  c.encoding = p.text("encoding", "");
  c.publish_raw = p.flag("publish_raw", true);
  c.publish_compressed = p.flag("publish_compressed", true);
  c.publish_camera_info = p.flag("publish_camera_info", true);
  c.max_fps = parse_max_fps(p.real("max_fps", 0.0));
  c.reliable = p.flag("reliable", false);
  const int64_t retries = p.integer("internal_retries", 1);
  // A source that stops pushing leaves the pipeline PLAYING with no bus error.
  c.stall_deadline_s = p.real("stall_deadline_s", 5.0);
  c.frame_timeout_s = p.real("frame_timeout_s", 5.0);
  c.options.packets = p.flag("packets", false);
  c.options.sinks = p.sinks("sinks");
  c.options.multicast_ttl = parse_multicast_ttl(p.integer("multicast_ttl", 1));
  c.hfov_deg = p.real("hfov_deg", 0.0);
  c.vfov_deg = p.real("vfov_deg", 0.0);
  c.zoom_topic = p.text("zoom_topic", "");
  c.zoom_step = parse_zoom_step(p.integer("zoom_step", 0));
  c.zoom_factor = parse_zoom_factor(p.real("zoom_factor", c.zoom_factor));
  c.snapshot_dir = parse_snapshot_dir(p.text("snapshot_dir", ""));
  c.record = p.flag("record_host", false);
  const std::string record_dir = p.text("record_dir", "");
  const std::string record_stem = p.text("record_stem", "");
  const std::string cap_dir = p.text("record_cap_dir", "");
  c.options.record.segment_s = parse_record_segment_s(p.integer("record_segment_s", 60));
  c.options.record.format = parse_record_format(p.text("record_format", "mp4"));
  c.record_min_free_mb = parse_record_min_free_mb(p.integer("record_min_free_mb", 500));
  c.record_dir_max_mb = parse_record_dir_max_mb(p.integer("record_dir_max_mb", 0));
  c.control_socket = p.text("control_socket", "");

  c.options.decode = ros && (c.publish_raw || c.publish_compressed);
  c.options.packets = ros && c.options.packets;
  if (c.gst_pipeline.empty()) {
    if (url.empty()) {
      throw std::invalid_argument("url  empty with gst_pipeline empty. Set url or gst_pipeline.");
    }
    parse_source(url);
    c.options.url = url;
    if (!c.options.decode && !c.options.packets && c.options.sinks.empty()) {
      throw std::invalid_argument(ros ? kNoOutput : kNoOutputWithoutRos);
    }
  } else {
    if (!ros) {
      throw std::invalid_argument("gst_pipeline  set without ROS. Clear gst_pipeline or run with ROS.");
    }
    c.options.decode = true;
    c.options.packets = false;
    c.options.sinks.clear();
  }
  c.options.latency_ms = static_cast<int>(parse_bounded("latency_ms", latency, 0, INT32_MAX));
  c.internal_retries = static_cast<int>(parse_bounded("internal_retries", retries, 0, INT32_MAX));
  for (const auto & [name, value] : {std::pair<const char *, double>{"stall_deadline_s", c.stall_deadline_s},
      {"frame_timeout_s", c.frame_timeout_s}})
  {
    if (!(value > 0.0)) {
      char text[96];
      std::snprintf(text, sizeof(text), "%s  %g, expected above 0", name, value);
      throw std::invalid_argument(text);
    }
  }
  const std::string topic_given = c.camera_topic;
  while (!c.camera_topic.empty() && c.camera_topic.front() == '/') {
    c.camera_topic.erase(0, 1);
  }
  while (!c.camera_topic.empty() && c.camera_topic.back() == '/') {
    c.camera_topic.pop_back();
  }
  if (c.camera_topic.empty() || c.camera_topic.find("//") != std::string::npos) {
    throw std::invalid_argument("camera_topic  '" + topic_given +
            "' invalid, expected a topic root such as skydroid/c12");
  }
  const std::string camera_folder = media_root + "/" + topic_camera(c.camera_topic);
  c.record_dir = parse_record_dir(record_dir.empty() ? camera_folder + "/videos" : record_dir);
  c.record_cap_dir = resolve_record_cap_dir(cap_dir, record_dir, media_root);
  if (c.snapshot_dir.empty()) {
    c.snapshot_dir = camera_folder + "/pictures";
  }
  if (!record_stem.empty()) {
    const std::string stem = parse_record_dir(record_stem, "record_stem");
    if (!path_within(stem, c.record_cap_dir) || stem == c.record_cap_dir) {
      throw std::invalid_argument("record_stem  '" + stem + "' outside record_cap_dir '" + c.record_cap_dir +
              "'. Set record_stem under record_cap_dir.");
    }
    c.record_stem = stem;
  }
  return c;
}

}  // namespace skydroid_cam_video
