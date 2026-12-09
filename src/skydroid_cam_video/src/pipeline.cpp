#include "skydroid_cam_video/pipeline.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <sys/statvfs.h>

namespace skydroid_cam_video
{

namespace
{

std::string decoder_chain(const PipelineOptions & o)
{
  const char * format = o.output == PixelFormat::Bgra8 ? "BGRx" : o.output == PixelFormat::Mono8 ? "GRAY8" :
    o.output == PixelFormat::Rgb8 ? "RGB" : "BGR";
  std::ostringstream s;
  if (o.hardware) {
    s << "nvv4l2decoder name=" << kDecoder << " ! nvvidconv";
    if (o.output == PixelFormat::Rgb8 || o.output == PixelFormat::Bgr8) {
      s << " ! video/x-raw,format=BGRx ! videoconvert";
    }
  } else {
    s << "avdec_" << codec_name(o.codec) << " name=" << kDecoder << " ! videoconvert";
  }
  s << " ! video/x-raw,format=" << format;
  return s.str();
}

std::string without_trailing_slashes(std::string path)
{
  while (path.size() > 1 && path.back() == '/') {
    path.pop_back();
  }
  return path;
}

std::string record_extension(RecordFormat format)
{
  return format == RecordFormat::Mkv ? "mkv" : "mp4";
}

// Calls fn(index, entry) for every <stamp>_<n>.<ext> in dir, in directory order.
template<typename Fn>
void for_each_record_index(const std::string & dir, const std::string & stamp, RecordFormat format,
  Fn fn)
{
  namespace fs = std::filesystem;
  const std::string head = stamp + "_";
  const std::string tail = "." + record_extension(format);
  std::error_code ec;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string name = it->path().filename().string();
    if (name.size() <= head.size() + tail.size() || name.compare(0, head.size(), head) != 0 ||
      name.compare(name.size() - tail.size(), tail.size(), tail) != 0)
    {
      continue;
    }
    const std::string digits = name.substr(head.size(), name.size() - head.size() - tail.size());
    if (digits.size() > 9 || digits.find_first_not_of("0123456789") != std::string::npos) {
      continue;
    }
    fn(std::stoi(digits), *it);
  }
}

}  // namespace

bool parse_port(const std::string & text, int & port)
{
  if (text.empty() || text.size() > 5 || text.find_first_not_of("0123456789") != std::string::npos) {
    return false;
  }
  port = std::stoi(text);
  return port >= 1 && port <= 65535;
}

Codec parse_codec(const std::string & value)
{
  if (value == "h264") {return Codec::H264;}
  if (value == "h265") {return Codec::H265;}
  throw std::invalid_argument("stream_encoding  " + value + " unknown, expected h264 or h265");
}

Transport parse_transport(const std::string & value)
{
  if (value == "tcp") {return Transport::Tcp;}
  if (value == "udp") {return Transport::Udp;}
  if (value == "auto") {return Transport::Auto;}
  throw std::invalid_argument("rtsp_transport  " + value + " unknown, expected tcp, udp or auto");
}

PixelFormat parse_pixel_format(const std::string & value)
{
  if (value == "bgr8") {return PixelFormat::Bgr8;}
  if (value == "rgb8") {return PixelFormat::Rgb8;}
  if (value == "mono8") {return PixelFormat::Mono8;}
  if (value == "bgra8") {return PixelFormat::Bgra8;}
  throw std::invalid_argument("output_encoding  " + value +
          " unknown, expected bgr8, rgb8, mono8 or bgra8");
}

Source parse_source(const std::string & url)
{
  const std::string bad = "url  " + url +
    " unsupported, expected rtsp://<device-ip>:<port>/<path> or udp://<bind-address>:<port>";
  Source src;
  if (url.find_first_of(" !\"'") != std::string::npos) {
    throw std::invalid_argument(bad);
  }
  if (url.rfind("rtsp://", 0) == 0 && url.size() > 7) {
    src.kind = Source::Kind::Rtsp;
    src.location = url;
    return src;
  }
  if (url.rfind("udp://", 0) != 0) {
    throw std::invalid_argument(bad);
  }
  const std::string rest = url.substr(6);
  const auto colon = rest.rfind(':');
  if (colon == std::string::npos || !parse_port(rest.substr(colon + 1), src.port)) {
    throw std::invalid_argument(bad);
  }
  src.kind = Source::Kind::Udp;
  src.address = colon == 0 ? "0.0.0.0" : rest.substr(0, colon);
  return src;
}

Sink parse_sink(const std::string & url)
{
  const std::string bad = "sinks  " + url + " unsupported, expected udp://<host>:<port>";
  if (url.rfind("udp://", 0) != 0) {
    throw std::invalid_argument(bad);
  }
  const std::string rest = url.substr(6);
  const auto colon = rest.rfind(':');
  Sink sink;
  if (colon == std::string::npos || colon == 0 || !parse_port(rest.substr(colon + 1), sink.port)) {
    throw std::invalid_argument(bad);
  }
  sink.host = rest.substr(0, colon);
  if (sink.host.find_first_of(" !\"'") != std::string::npos) {
    throw std::invalid_argument(bad);
  }
  return sink;
}

std::vector<Sink> parse_sinks(const std::vector<std::string> & urls)
{
  std::vector<Sink> out;
  std::set<std::pair<std::string, int>> seen;
  for (const auto & url : urls) {
    Sink sink = parse_sink(url);
    std::string key = sink.host;
    std::transform(key.begin(), key.end(), key.begin(),
      [](unsigned char c) {return static_cast<char>(std::tolower(c));});
    if (!seen.emplace(key, sink.port).second) {
      throw std::invalid_argument("sinks  " + url + " repeated, list each host:port once");
    }
    out.push_back(sink);
  }
  return out;
}

int parse_multicast_ttl(int64_t value)
{
  return static_cast<int>(parse_bounded("multicast_ttl", value, 1, 255));
}

RecordFormat parse_record_format(const std::string & value)
{
  if (value == "mp4") {return RecordFormat::Mp4;}
  if (value == "mkv") {return RecordFormat::Mkv;}
  throw std::invalid_argument("record_format  " + value + " unknown, expected mp4 or mkv");
}

int parse_record_segment_s(int64_t value)
{
  return static_cast<int>(parse_bounded("record_segment_s", value, 0, 3600));
}

int64_t parse_record_min_free_mb(int64_t value)
{
  return parse_bounded("record_min_free_mb", value, 0);
}

int64_t parse_record_dir_max_mb(int64_t value)
{
  return parse_bounded("record_dir_max_mb", value, 0);
}

int64_t parse_bounded(const char * name, int64_t value, int64_t lo, int64_t hi)
{
  if (value < lo || value > hi) {
    throw std::invalid_argument(std::string(name) + "  " + std::to_string(value) + ", expected " +
            std::to_string(lo) + (hi == INT64_MAX ? " or above" : " to " + std::to_string(hi)));
  }
  return value;
}

std::string parse_record_dir(const std::string & dir, const char * name)
{
  if (dir.empty() || dir.front() != '/' || dir.find_first_of("\"%") != std::string::npos) {
    throw std::invalid_argument(std::string(name) + "  '" + dir +
            "' unsupported, expected an absolute path without \" or %");
  }
  return without_trailing_slashes(dir);
}

std::string record_location(const std::string & dir, const std::string & base, RecordFormat format)
{
  return (dir == "/" ? "" : dir) + "/" + base + "_%03d." + record_extension(format);
}

int next_record_index(const std::string & dir, const std::string & base, RecordFormat format)
{
  int next = 0;
  for_each_record_index(dir, base, format,
    [&next](int index, const std::filesystem::directory_entry &) {
      next = std::max(next, index + 1);
    });
  return next;
}

std::optional<uint64_t> free_megabytes(const std::string & dir)
{
  struct statvfs st{};
  if (statvfs(dir.c_str(), &st) != 0) {
    return std::nullopt;
  }
  // f_bavail, not f_bfree: the root reserve is not writable by the node.
  return static_cast<uint64_t>(st.f_bavail) * st.f_frsize / kBytesPerMb;
}

bool record_space_ok(uint64_t free_mb, int64_t min_free_mb)
{
  return min_free_mb <= 0 || free_mb >= static_cast<uint64_t>(min_free_mb);
}

std::string record_cap_dir(const std::string & record_dir)
{
  return std::filesystem::path(record_dir).parent_path().string();
}

std::string resolve_record_cap_dir(const std::string & cap_dir, const std::string & record_dir,
  const std::string & media_root)
{
  // The default record_dir nests the camera folder, so its parent is not the shared media folder.
  const std::string dir = record_dir.empty() ? media_root : parse_record_dir(record_dir);
  if (cap_dir.empty()) {
    return record_dir.empty() ? media_root : record_cap_dir(dir);
  }
  const std::string cap = parse_record_dir(cap_dir, "record_cap_dir");
  // The cap subtracts this node's own segments from the scan, so it must cover record_dir.
  if (!path_within(dir, cap)) {
    throw std::invalid_argument("record_cap_dir  '" + cap + "' does not contain record_dir '" + dir +
            "'. Set record_cap_dir to a parent of record_dir.");
  }
  return cap;
}

std::optional<uint64_t> folder_bytes(const std::string & dir)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::recursive_directory_iterator it(dir, fs::directory_options::skip_permission_denied, ec);
  if (ec) {
    return std::nullopt;
  }
  uint64_t total = 0;
  // A failed increment ends the walk at the end iterator with ec set: the total so far is partial.
  for (const fs::recursive_directory_iterator end; it != end; it.increment(ec)) {
    std::error_code fec;
    // A file deleted between the listing and its stat is skipped, not an error.
    if (it->is_regular_file(fec) && !it->is_symlink(fec)) {
      const auto size = it->file_size(fec);
      if (!fec) {
        total += size;
      }
    }
  }
  if (ec) {
    return std::nullopt;
  }
  return total;
}

bool record_cap_ok(uint64_t used_bytes, int64_t max_mb)
{
  if (max_mb <= 0) {
    return true;
  }
  // A cap of 2^44 MB or more overflows a 64-bit byte count, and no folder reaches it.
  if (static_cast<uint64_t>(max_mb) > UINT64_MAX / kBytesPerMb) {
    return true;
  }
  return used_bytes < static_cast<uint64_t>(max_mb) * kBytesPerMb;
}

SegmentBytes segment_bytes(const std::string & dir, const std::string & stamp, RecordFormat format,
  int first)
{
  SegmentBytes out;
  out.last_index = first - 1;
  // A deleted segment leaves a gap: every index present from first upward counts.
  for_each_record_index(dir, stamp, format,
    [&out, first](int index, const std::filesystem::directory_entry & entry) {
      if (index < first) {
        return;
      }
      std::error_code ec;
      const auto size = std::filesystem::file_size(entry.path(), ec);
      if (ec) {
        return;
      }
      out.bytes += size;
      out.last_index = std::max(out.last_index, index);
    });
  return out;
}

bool record_cap_stop(uint64_t used_bytes, int64_t max_mb, const SegmentBytes & own, int first, int segment_s,
  int & reached_index)
{
  if (record_cap_ok(used_bytes, max_mb)) {
    reached_index = -1;
    return false;
  }
  if (segment_s == 0) {
    // An unsplit recording opens no next segment to wait for.
    return true;
  }
  if (reached_index < 0) {
    // Before the first segment opens, that segment is the one to finish.
    reached_index = std::max(own.last_index, first);
    return false;
  }
  return own.last_index > reached_index;
}

std::string parse_snapshot_dir(const std::string & dir)
{
  if (dir.empty()) {
    return dir;
  }
  if (dir.front() != '/') {
    throw std::invalid_argument("snapshot_dir  '" + dir + "' unsupported, expected an absolute path");
  }
  return without_trailing_slashes(dir);
}

bool path_within(const std::string & path, const std::string & dir)
{
  if (path.empty() || dir.empty()) {
    return false;
  }
  const auto normal = [](const std::string & p) {
      return without_trailing_slashes(std::filesystem::path(p).lexically_normal().string());
    };
  const std::string p = normal(path);
  const std::string d = normal(dir);
  const std::string prefix = d == "/" ? d : d + "/";
  return p == d || p.compare(0, prefix.size(), prefix) == 0;
}

bool photo_capped(const std::string & dir, const std::string & cap_dir, int64_t max_mb)
{
  return max_mb > 0 && path_within(dir, cap_dir);
}

std::string photo_refusal(const PhotoSpace & s)
{
  const std::string head = "snapshot refused - ";
  if (!s.writable) {
    return head + s.dir + " not writable. Choose a writable photo folder.";
  }
  if (!s.free_mb) {
    return head + s.dir + " free space unreadable. Choose a photo folder on a local disk.";
  }
  if (!record_space_ok(*s.free_mb, s.min_free_mb)) {
    return head + s.dir + " free " + std::to_string(*s.free_mb) + " MB, minimum free space " +
           std::to_string(s.min_free_mb) + " MB. Free disk space or choose a photo folder on another disk.";
  }
  if (!photo_capped(s.dir, s.cap_dir, s.max_mb)) {
    return "";
  }
  if (!s.cap_used_bytes) {
    return head + s.cap_dir + " size unreadable. Set the size cap to 0 or choose a photo folder outside " +
           s.cap_dir + ".";
  }
  if (!record_cap_ok(*s.cap_used_bytes, s.max_mb)) {
    return head + s.cap_dir + " used " + std::to_string(*s.cap_used_bytes / kBytesPerMb) +
           " MB, size cap " + std::to_string(s.max_mb) + " MB. Delete files on the Media page.";
  }
  return "";
}

bool is_multicast(const std::string & host)
{
  int octets[4];
  char tail = 0;
  if (std::sscanf(host.c_str(), "%d.%d.%d.%d%c", &octets[0], &octets[1], &octets[2], &octets[3],
    &tail) != 4 || host.find_first_not_of("0123456789.") != std::string::npos)
  {
    return false;
  }
  for (int o : octets) {
    if (o < 0 || o > 255) {return false;}
  }
  return octets[0] >= 224 && octets[0] <= 239;
}

std::string codec_name(Codec codec)
{
  return codec == Codec::H264 ? "h264" : "h265";
}

bool carries_picture(const uint8_t * data, std::size_t size, Codec codec)
{
  std::size_t at = 0;
  while (at < size) {
    if (size - at < 5) {
      return true;
    }
    const std::size_t length = (std::size_t{data[at]} << 24) | (std::size_t{data[at + 1]} << 16) |
      (std::size_t{data[at + 2]} << 8) | data[at + 3];
    at += 4;
    if (length == 0 || length > size - at) {
      return true;
    }
    // Coded slice NAL unit types: H.265 0 to 31; H.264 1 to 5, 20 and 21.
    const int type = codec == Codec::H265 ? (data[at] >> 1) & 0x3f : data[at] & 0x1f;
    if (codec == Codec::H265 ? type < 32 : ((type >= 1 && type <= 5) || type == 20 || type == 21)) {
      return true;
    }
    at += length;
  }
  return false;
}

// mp4mux fails on a buffer without PTS, splitmuxsink on a backward timestamp or, in 1.20, a leading delta unit.
bool record_gate(RecordGate & g, RecordUnit & u)
{
  // A camera that ends an access unit after each parameter set splits a key frame; only the first part has a PTS.
  if (!u.picture) {
    // The avc or hvc1 caps carry the parameter sets.
    if (u.pts != kNoTime) {
      g.unit_pts = u.pts;
    }
    return false;
  }
  if (u.pts == kNoTime) {
    u.pts = g.unit_pts != kNoTime ? g.unit_pts : u.dts;
    // splitmuxsink 1.20 aborts the process on a key frame without DTS when the other units carry one.
    if (u.dts == kNoTime) {
      u.dts = u.pts;
    }
  }
  g.unit_pts = kNoTime;
  // An idle RTSP server replays its backlog without timestamps; times invented for it run ahead of the live stream.
  if (u.pts == kNoTime) {
    g.need_key = true;
    return false;
  }
  const uint64_t ts = u.dts != kNoTime ? u.dts : u.pts;
  if (g.last_ts != kNoTime && ts < g.last_ts) {
    g.need_key = true;
    return false;
  }
  if (g.need_key && u.delta) {
    return false;
  }
  g.need_key = false;
  g.last_ts = ts;
  return true;
}

std::string build_pipeline(const PipelineOptions & o)
{
  const Source src = parse_source(o.url);
  const std::string codec = codec_name(o.codec);
  std::ostringstream s;

  if (src.kind == Source::Kind::Rtsp) {
    s << "rtspsrc location=" << src.location << " latency=" << o.latency_ms << " drop-on-latency=true";
    if (o.transport == Transport::Tcp) {
      s << " protocols=tcp";
    } else if (o.transport == Transport::Udp) {
      s << " protocols=udp";
    }
  } else {
    s << "udpsrc address=" << src.address << " port=" << src.port << " buffer-size=" << kUdpBufferSize
      << " caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name="
      << (o.codec == Codec::H264 ? "H264" : "H265") << "\""
      << " ! rtpjitterbuffer latency=" << o.latency_ms << " drop-on-latency=true";
  }

  // Parameter sets before every key frame let a relay receiver or packets subscriber join mid-stream.
  s << " ! rtp" << codec << "depay ! " << codec << "parse name=" << kParser << " config-interval=-1"
    << " ! video/x-" << codec << ",stream-format=byte-stream,alignment=au ! tee name=t";

  // Leaky queues: a slow branch drops its own data instead of blocking the tee for the others.
  const char * queue = " t. ! queue leaky=downstream ! ";
  if (o.decode) {
    s << queue << decoder_chain(o) << " ! appsink name=" << kFrameSink << " sync=false";
  }
  if (o.packets) {
    s << queue << "appsink name=" << kPacketSink << " sync=false";
  }
  for (const Sink & sink : o.sinks) {
    s << queue << "rtp" << codec << "pay config-interval=1 pt=96 ! udpsink host=" << sink.host
      << " port=" << sink.port << " sync=false async=false";
    if (is_multicast(sink.host)) {
      s << " ttl-mc=" << o.multicast_ttl;
    }
  }
  if (o.record.enabled) {
    // The branch parser repackages byte-stream as the avc or hvc1 form mp4mux accepts; splitmuxsink cuts on key frames.
    // An unsplit mp4 is fragmented while written, readable up to its last fragment after a crash, and plain after EOS.
    const char * muxer = o.record.format == RecordFormat::Mkv ? "matroskamux" :
      o.record.segment_s == 0 ? "\"mp4mux fragment-duration=1000 fragment-mode=first-moov-then-finalise\"" : "mp4mux";
    s << queue << codec << "parse name=" << kRecordParser << " ! splitmuxsink name=" << kRecordSink
      << " muxer=" << muxer
      << " location=\"" << o.record.location << "\" start-index=" << o.record.start_index
      << " max-size-time=" << static_cast<uint64_t>(o.record.segment_s) * 1000000000ULL;
  }
  return s.str();
}

std::string ros_encoding(const std::string & f)
{
  if (f == "GRAY8") {return "mono8";}
  if (f == "GRAY16_LE") {return "mono16";}
  if (f == "RGB") {return "rgb8";}
  if (f == "BGR") {return "bgr8";}
  if (f == "RGBA") {return "rgba8";}
  if (f == "BGRA" || f == "BGRx") {return "bgra8";}
  return "";
}

namespace
{

std::vector<std::string> topic_segments(const std::string & topic)
{
  std::vector<std::string> parts;
  std::string cur;
  for (char c : topic) {
    if (c == '/') {
      if (!cur.empty()) {parts.push_back(cur);}
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  if (!cur.empty()) {parts.push_back(cur);}
  return parts;
}

}  // namespace

std::string snapshot_basename(const std::string & topic)
{
  const auto parts = topic_segments(topic);
  if (parts.empty()) {return "camera";}
  if (parts.size() == 1) {return parts[0];}
  return parts[parts.size() - 2] + "_" + parts.back();
}

std::string topic_camera(const std::string & topic)
{
  const auto parts = topic_segments(topic);
  if (parts.empty()) {return "camera";}
  return parts.size() == 1 ? parts[0] : parts[parts.size() - 2];
}

std::string record_basename(const std::string & topic, const std::string & stamp)
{
  const auto parts = topic_segments(topic);
  const std::string camera = topic_camera(topic);
  return parts.size() < 2 ? camera + "_" + stamp : camera + "_" + stamp + "_" + parts.back();
}

std::string photo_filename(const std::string & topic, const std::string & stamp, int ms)
{
  char tail[8];
  std::snprintf(tail, sizeof(tail), "%03d", ms % 1000);
  const auto parts = topic_segments(topic);
  const std::string head = topic_camera(topic) + "_" + stamp + "_" + tail;
  return (parts.size() < 2 ? head : head + "_" + parts.back()) + ".jpg";
}

bool next_attempt_hardware(bool hardware, bool last_delivered_frames, bool last_received_data)
{
  return hardware && (last_delivered_frames || !last_received_data);
}

double parse_max_fps(double value)
{
  if (!std::isfinite(value) || value < 0.0) {
    char text[96];
    std::snprintf(text, sizeof(text), "max_fps  %g, expected 0 or above", value);
    throw std::invalid_argument(text);
  }
  return value;
}

bool frame_due(int64_t & due_ns, int64_t now_ns, double max_fps)
{
  if (!(max_fps > 0.0)) {
    return true;
  }
  const int64_t period = std::max<int64_t>(1, std::llround(1e9 / max_fps));
  // A first frame, or a source a whole period late, restarts the grid at this frame.
  if (due_ns == 0 || now_ns - due_ns >= period) {
    due_ns = now_ns + period;
    return true;
  }
  if (now_ns >= due_ns) {
    due_ns += period;
    return true;
  }
  return false;
}

}  // namespace skydroid_cam_video
