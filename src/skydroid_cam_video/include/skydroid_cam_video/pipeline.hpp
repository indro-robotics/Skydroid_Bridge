#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace skydroid_cam_video
{

enum class Codec { H264, H265 };
enum class Transport { Tcp, Udp, Auto };
enum class PixelFormat { Bgr8, Rgb8, Mono8, Bgra8 };
enum class RecordFormat { Mp4, Mkv };

struct Source
{
  enum class Kind { Rtsp, Udp };
  Kind kind{Kind::Rtsp};
  std::string location;
  std::string address;
  int port{0};
};

struct Sink
{
  std::string host;
  int port{0};
};

struct Recording
{
  bool enabled{false};
  // splitmuxsink pattern with one %d, the segment index.
  std::string location;
  int start_index{0};
  int segment_s{0};
  RecordFormat format{RecordFormat::Mp4};
};

struct PipelineOptions
{
  std::string url;
  Codec codec{Codec::H264};
  Transport transport{Transport::Tcp};
  int latency_ms{0};
  bool hardware{true};
  PixelFormat output{PixelFormat::Bgr8};
  bool decode{true};
  bool packets{false};
  std::vector<Sink> sinks;
  int multicast_ttl{1};
  Recording record;
};

constexpr const char * kFrameSink = "frames";
constexpr const char * kPacketSink = "packets";
constexpr const char * kParser = "parse";
constexpr const char * kDecoder = "decode";
constexpr const char * kRecordSink = "record";
constexpr const char * kRecordParser = "record_parse";
// Key frame bursts overflow the stock 212992-byte receive buffer; the kernel caps this request at net.core.rmem_max.
constexpr int kUdpBufferSize = 26214400;

// Each parser throws std::invalid_argument with a log-ready message naming the parameter.
Codec parse_codec(const std::string & value);
Transport parse_transport(const std::string & value);
PixelFormat parse_pixel_format(const std::string & value);
Source parse_source(const std::string & url);
Sink parse_sink(const std::string & url);
// Two payloaders on one host:port interleave two SSRCs, which a receiver without SSRC demux cannot decode.
std::vector<Sink> parse_sinks(const std::vector<std::string> & urls);
int parse_multicast_ttl(int64_t value);
RecordFormat parse_record_format(const std::string & value);
int parse_record_segment_s(int64_t value);
int64_t parse_record_min_free_mb(int64_t value);
int64_t parse_record_dir_max_mb(int64_t value);
int64_t parse_bounded(const char * name, int64_t value, int64_t lo, int64_t hi = INT64_MAX);
// Absolute and free of the characters a gst_parse_launch location or a printf pattern would read.
std::string parse_record_dir(const std::string & dir, const char * name = "record_dir");
// IPv4 literal in 224.0.0.0/4; a hostname is never multicast.
bool is_multicast(const std::string & host);
bool parse_port(const std::string & text, int & port);

std::string codec_name(Codec codec);
// True when an access unit of NAL units with 4-byte length prefixes holds a coded slice; a malformed one counts as one.
bool carries_picture(const uint8_t * data, std::size_t size, Codec codec);

// An absent buffer timestamp; equals GST_CLOCK_TIME_NONE.
constexpr uint64_t kNoTime = UINT64_MAX;

// One access unit at the record branch.
struct RecordUnit
{
  uint64_t pts{kNoTime};
  uint64_t dts{kNoTime};
  bool picture{true};
  bool delta{false};
};

// Record branch state of one pipeline open.
struct RecordGate
{
  bool need_key{true};
  uint64_t last_ts{kNoTime};
  // The timestamp of the parameter sets that opened the access unit the next picture completes.
  uint64_t unit_pts{kNoTime};
};

// False drops the unit; true passes it with the timestamps it enters the muxer with, from a key frame on.
bool record_gate(RecordGate & gate, RecordUnit & unit);

// <dir>/<base>_%03d.<ext>
std::string record_location(const std::string & dir, const std::string & base, RecordFormat format);
// One past the highest <base>_<n>.<ext> in dir, so a resumed series never overwrites a segment.
int next_record_index(const std::string & dir, const std::string & base, RecordFormat format);
std::optional<uint64_t> free_megabytes(const std::string & dir);
bool record_space_ok(uint64_t free_mb, int64_t min_free_mb);

constexpr uint64_t kBytesPerMb = 1024 * 1024;

// The parent of record_dir.
std::string record_cap_dir(const std::string & record_dir);
// cap_dir, else media_root for an empty record_dir, else its parent; throws unless cap_dir contains record_dir.
std::string resolve_record_cap_dir(const std::string & cap_dir, const std::string & record_dir,
  const std::string & media_root);
// Regular files below dir, symlinks not followed, folders without permission skipped; nullopt when the walk stops early.
std::optional<uint64_t> folder_bytes(const std::string & dir);
// A folder at the cap is full: recording needs used strictly below max_mb. 0 disables the cap.
bool record_cap_ok(uint64_t used_bytes, int64_t max_mb);

struct SegmentBytes
{
  uint64_t bytes{0};
  // Highest index found, first - 1 when no segment exists yet.
  int last_index{-1};
};
// Segments <base>_<n>.<ext> with n from first upward, across gaps.
SegmentBytes segment_bytes(const std::string & dir, const std::string & base, RecordFormat format,
  int first);
// True once a segment past reached_index, the one open at the crossing, opened; at the crossing with segment_s 0.
bool record_cap_stop(uint64_t used_bytes, int64_t max_mb, const SegmentBytes & own, int first, int segment_s,
  int & reached_index);

// Empty, or an absolute folder without trailing slashes; throws std::invalid_argument naming snapshot_dir.
std::string parse_snapshot_dir(const std::string & dir);
// True when path is dir or lies below it, compared by whole path segments.
bool path_within(const std::string & path, const std::string & dir);

// A photo counts against the cap only when it lands in the media folder the cap measures.
bool photo_capped(const std::string & dir, const std::string & cap_dir, int64_t max_mb);

struct PhotoSpace
{
  std::string dir;
  bool writable{false};
  std::optional<uint64_t> free_mb;
  int64_t min_free_mb{0};
  std::string cap_dir;
  int64_t max_mb{0};
  // Read only when photo_capped holds.
  std::optional<uint64_t> cap_used_bytes;
};
// Empty when a photo may be written to dir, else the refusal with the way out.
std::string photo_refusal(const PhotoSpace & space);

std::string build_pipeline(const PipelineOptions & options);

// ROS encoding for a GStreamer video format name; empty when no unambiguous mapping exists.
std::string ros_encoding(const std::string & gst_format);

// Last two segments of the camera topic joined by an underscore: skydroid/c12/visible gives c12_visible.
std::string snapshot_basename(const std::string & camera_topic);
// Second to last segment of the camera topic, the camera name: skydroid/c12/visible gives c12.
std::string topic_camera(const std::string & camera_topic);
// Segment head of a recording named by the node itself: <camera>_<stamp>_<stream>.
std::string record_basename(const std::string & camera_topic, const std::string & stamp);
// File name of a photo named by the node itself: <camera>_<stamp>_<mmm>_<stream>.jpg.
std::string photo_filename(const std::string & camera_topic, const std::string & stamp, int ms);

// Software follows a hardware attempt that received encoded data but produced no frame.
bool next_attempt_hardware(bool hardware, bool last_delivered_frames, bool last_received_data);

// 0 or above and finite; throws std::invalid_argument naming max_fps.
double parse_max_fps(double value);

// True when a frame at now_ns goes out under max_fps; due_ns steps by whole periods from the first frame, 0 before it.
bool frame_due(int64_t & due_ns, int64_t now_ns, double max_fps);

}  // namespace skydroid_cam_video
