#pragma once

#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "skydroid_cam_video/pipeline.hpp"

namespace skydroid_cam_video
{

// Parameters read at start only; every other one also applies at runtime.
extern const std::set<std::string> kStartOnly;
// Refusal of a stream without decoder, packets or sink, with and without ROS.
extern const char * const kNoOutput;
extern const char * const kNoOutputWithoutRos;

class ParameterSource
{
public:
  virtual ~ParameterSource() = default;
  virtual std::string text(const std::string & name, const std::string & def) = 0;
  virtual bool flag(const std::string & name, bool def) = 0;
  virtual int64_t integer(const std::string & name, int64_t def) = 0;
  virtual double real(const std::string & name, double def) = 0;
  // A list of udp://<host>:<port>; an empty list is none.
  virtual std::vector<Sink> sinks(const std::string & name) = 0;
};

// The -p <name>:=<value> pairs of a run without ROS.
class ArgvParameters : public ParameterSource
{
public:
  // Throws std::invalid_argument on any token other than -p <name>:=<value>.
  explicit ArgvParameters(const std::vector<std::string> & args);
  std::string text(const std::string & name, const std::string & def) override;
  bool flag(const std::string & name, bool def) override;
  int64_t integer(const std::string & name, int64_t def) override;
  double real(const std::string & name, double def) override;
  std::vector<Sink> sinks(const std::string & name) override;
  // Throws std::invalid_argument naming the first parameter given and never read.
  void check_all_read() const;

private:
  const std::string * find(const std::string & name);

  std::map<std::string, std::string> values_;
  std::set<std::string> read_;
};

struct NodeConfig
{
  std::string gst_pipeline;
  PipelineOptions options;
  std::string camera_topic;
  std::string encoding;
  int internal_retries{1};
  double stall_deadline_s{5.0};
  double frame_timeout_s{5.0};
  double max_fps{0.0};
  std::string snapshot_dir;
  std::string record_dir;
  // Absolute path of a recording series without its index and extension; a series in record_dir by default.
  std::string record_stem;
  std::string record_cap_dir;
  int64_t record_min_free_mb{500};
  int64_t record_dir_max_mb{0};
  bool record{false};
  std::string control_socket;
  bool publish_raw{true};
  bool publish_compressed{true};
  bool publish_camera_info{true};
  bool reliable{false};
  std::string frame_id;
  std::string camera_info_path;
  double hfov_deg{0.0};
  double vfov_deg{0.0};
  std::string zoom_topic;
  int64_t zoom_step{0};
  double zoom_factor{std::numeric_limits<double>::quiet_NaN()};
};

// Throws std::invalid_argument; ros false leaves image and packet outputs off; defaults land in <media_root>/<camera>/videos and pictures.
NodeConfig read_parameters(ParameterSource & src, bool ros, const std::string & media_root);

}  // namespace skydroid_cam_video
