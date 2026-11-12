#include "skydroid_cam_video/video_node.hpp"

#include <gst/video/video.h>

#include <limits>
#include <optional>
#include <stdexcept>

#include <pluginlib/class_loader.hpp>
#include <camera_calibration_parsers/parse.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "skydroid_cam_video/camera_model.hpp"

namespace skydroid_cam_video
{

namespace
{

constexpr int kThrottleMs = 5000;
constexpr auto kRefusalTick = std::chrono::milliseconds(250);

std::vector<Sink> sinks_from_parameter(const rclcpp::Parameter & p)
{
  std::vector<Sink> out;
  // `-p sinks:=[]` arrives untyped, so any empty array means no sinks.
  switch (p.get_type()) {
    case rclcpp::ParameterType::PARAMETER_STRING_ARRAY:
      return parse_sinks(p.as_string_array());
    case rclcpp::ParameterType::PARAMETER_STRING:
      if (!p.as_string().empty()) {
        out.push_back(parse_sink(p.as_string()));
      }
      return out;
    case rclcpp::ParameterType::PARAMETER_BYTE_ARRAY:
    case rclcpp::ParameterType::PARAMETER_BOOL_ARRAY:
    case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY:
    case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: {
        const auto v = p.get_value_message();
        if (v.byte_array_value.empty() && v.bool_array_value.empty() && v.integer_array_value.empty() &&
          v.double_array_value.empty())
        {
          return out;
        }
        break;
      }
    case rclcpp::ParameterType::PARAMETER_NOT_SET:
      return out;
    default:
      break;
  }
  throw std::invalid_argument("sinks  " + p.value_to_string() +
          " unsupported, expected a list of udp://<host>:<port>");
}

// Declares each parameter as it is read, so the node's parameters are the ones read_parameters takes.
class RosParameters : public ParameterSource
{
public:
  explicit RosParameters(rclcpp::Node & node)
  : node_(node) {}

  std::string text(const std::string & name, const std::string & def) override
  {
    return node_.declare_parameter<std::string>(name, def);
  }
  bool flag(const std::string & name, bool def) override
  {
    return node_.declare_parameter<bool>(name, def);
  }
  int64_t integer(const std::string & name, int64_t def) override
  {
    return node_.declare_parameter<int64_t>(name, def);
  }
  double real(const std::string & name, double def) override
  {
    return node_.declare_parameter<double>(name, def);
  }
  std::vector<Sink> sinks(const std::string & name) override
  {
    rcl_interfaces::msg::ParameterDescriptor any;
    any.dynamic_typing = true;
    node_.declare_parameter(name, rclcpp::ParameterValue(std::vector<std::string>{}), any);
    return sinks_from_parameter(node_.get_parameter(name));
  }

private:
  rclcpp::Node & node_;
};

}  // namespace

VideoNode::VideoNode(const rclcpp::NodeOptions & options)
: Node("video_node", options), zoom_factor_(std::numeric_limits<double>::quiet_NaN()),
  zoom_factor_param_(std::numeric_limits<double>::quiet_NaN())
{
  gst_init(nullptr, nullptr);
  try {
    RosParameters params(*this);
    config_ = read_parameters(params, true, media_root());
  } catch (const std::invalid_argument & e) {
    // main exits on invalid_argument without logging, so the manager needs this line.
    RCLCPP_FATAL(get_logger(), "%s", e.what());
    throw;
  } catch (const rclcpp::exceptions::InvalidParameterTypeException & e) {
    RCLCPP_FATAL(get_logger(), "%s", e.what());
    throw std::invalid_argument(e.what());
  }
  zoom_step_ = config_.zoom_step;
  zoom_factor_param_ = config_.zoom_factor;
  if ((config_.hfov_deg > 0.0) != (config_.vfov_deg > 0.0)) {
    RCLCPP_WARN(get_logger(), "hfov_deg  %.2f, vfov_deg %.2f, expected both above 0 or neither. "
      "Set the other field of view.", config_.hfov_deg, config_.vfov_deg);
  }

  StreamCore::Hooks hooks;
  hooks.frame = [this](GstSample * s, GstElement * e, const FrameInfo & f) {on_frame(s, e, f);};
  hooks.packet = [this](GstSample * s, GstElement * e) {on_packet(s, e);};
  hooks.record_stopped = [this]() {
      try {
        set_parameter(rclcpp::Parameter("record_host", false));
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "record_host  not set false: %s", e.what());
      }
    };
  hooks.record_request = [this](bool on) {return set_record(on);};
  // std::exit runs from the pipeline thread, so rclcpp shuts down first.
  hooks.before_exit = []() {rclcpp::shutdown();};
  core_ = std::make_unique<StreamCore>(config_, true,
      [this](LogLevel level, const std::string & text) {log(level, text);}, hooks);
  if (config_.record && !core_->recording()) {
    // Before the callback exists, so the parameter reads the state the stream runs in.
    set_parameter(rclcpp::Parameter("record_host", false));
    refusal_events_ = create_publisher<rcl_interfaces::msg::ParameterEvent>("/parameter_events",
        rclcpp::ParameterEventsQoS());
    refusal_timer_ = create_wall_timer(kRefusalTick, [this]() {announce_refusal();});
  }
  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & p) {return on_parameters(p);});
  try {
    create_interfaces();
    core_->start();
  } catch (const std::invalid_argument & e) {
    RCLCPP_FATAL(get_logger(), "%s", e.what());
    throw;
  }
}

VideoNode::~VideoNode()
{
  if (core_) {
    core_->stop();
  }
}

void VideoNode::log(LogLevel level, const std::string & text)
{
  switch (level) {
    case LogLevel::Info: RCLCPP_INFO(get_logger(), "%s", text.c_str()); break;
    case LogLevel::Warn: RCLCPP_WARN(get_logger(), "%s", text.c_str()); break;
    case LogLevel::Error: RCLCPP_ERROR(get_logger(), "%s", text.c_str()); break;
    case LogLevel::Fatal: RCLCPP_FATAL(get_logger(), "%s", text.c_str()); break;
  }
}

// Repeats the record_host false event to every subscriber matched since the last tick.
void VideoNode::announce_refusal()
{
  if (!refusal_events_) {
    return;
  }
  if (get_parameter("record_host").as_bool()) {
    refusal_events_.reset();
    refusal_timer_->cancel();
    return;
  }
  const size_t matched = refusal_events_->get_subscription_count();
  if (matched > refusal_matched_) {
    rcl_interfaces::msg::ParameterEvent event;
    event.stamp = now();
    event.node = get_fully_qualified_name();
    event.changed_parameters.push_back(rclcpp::Parameter("record_host", false).to_parameter_msg());
    refusal_events_->publish(event);
  }
  refusal_matched_ = matched;
}

void VideoNode::create_interfaces()
{
  const std::string root = "/" + config_.camera_topic;
  rclcpp::QoS qos = rclcpp::QoS(rclcpp::KeepLast(5)).durability_volatile();
  if (config_.reliable) {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  RCLCPP_INFO(get_logger(), "QoS: %s", config_.reliable ? "RELIABLE" : "BEST_EFFORT");

  if (config_.options.decode) {
    if (config_.publish_raw) {
      image_pub_ = create_publisher<sensor_msgs::msg::Image>(root + "/image_raw", qos);
    }
    if (config_.publish_compressed) {
      try {
        compressed_loader_ = std::make_shared<image_transport::PubLoader>("image_transport",
            "image_transport::PublisherPlugin");
        compressed_pub_ = compressed_loader_->createSharedInstance("image_transport/compressed_pub");
        compressed_pub_->advertise(this, root + "/image_raw", qos.get_rmw_qos_profile());
      } catch (const std::exception & e) {
        compressed_pub_.reset();
        RCLCPP_ERROR(get_logger(), "image_raw/compressed  not published, %s. Install "
          "ros-humble-compressed-image-transport.", e.what());
      }
    }
  }
  if (config_.options.decode && config_.publish_camera_info) {
    camera_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>(root + "/camera_info", qos);

    if (!config_.camera_info_path.empty()) {
      const std::string scheme = "file://";
      std::string url = config_.camera_info_path;
      if (url.front() == '/') {
        url = scheme + url;
      }
      const std::string file = url.rfind(scheme, 0) == 0 ? url.substr(scheme.size()) : "";
      std::string cname;
      sensor_msgs::msg::CameraInfo info;
      if (!file.empty() && file.front() == '/' &&
        camera_calibration_parsers::readCalibration(file, cname, info))
      {
        calibration_ = info;
        RCLCPP_INFO(get_logger(), "camera_info_path  %s loaded", url.c_str());
      } else {
        RCLCPP_WARN(get_logger(), "camera_info_path  %s unreadable, publishing the default "
          "camera_info. Fix the path or clear camera_info_path.", url.c_str());
      }
    } else {
      RCLCPP_INFO(get_logger(), "camera_info_path  empty, publishing the default camera_info");
    }
  }
  if (config_.options.packets) {
    packet_pub_ = create_publisher<foxglove_msgs::msg::CompressedVideo>(root + "/packets", qos);
  }
  if (config_.publish_camera_info && !config_.zoom_topic.empty()) {
    // Generic subscription: this package builds without skydroid_msgs.
    try {
      zoom_sub_ = create_generic_subscription(config_.zoom_topic, "skydroid_msgs/msg/ZoomState",
          rclcpp::QoS(1).reliable().transient_local(),
          [this](std::shared_ptr<rclcpp::SerializedMessage> m) {
            const auto & raw = m->get_rcl_serialized_message();
            zoom_factor_ = zoom_factor_from_cdr(raw.buffer, raw.buffer_length);
          });
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "zoom_topic %s ignored: %s", config_.zoom_topic.c_str(), e.what());
    }
  }
}

std::pair<bool, std::string> VideoNode::set_record(bool on)
{
  rcl_interfaces::msg::SetParametersResult result;
  try {
    result = set_parameter(rclcpp::Parameter("record_host", on));
  } catch (const std::exception & e) {
    return {false, std::string("record_host  ") + e.what()};
  }
  if (!result.successful) {
    return {false, result.reason};
  }
  return {true, on ? "Record host  " + core_->record_dir() : "Record host  off"};
}

rcl_interfaces::msg::SetParametersResult VideoNode::on_parameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const auto refuse = [&result](const std::string & reason) {
      result.successful = false;
      result.reason = reason;
      return result;
    };
  RuntimeChange change;
  std::optional<int64_t> zoom_step;
  std::optional<double> zoom_factor;
  for (const auto & p : parameters) {
    const std::string & name = p.get_name();
    try {
      if (name == "record_host") {
        change.record = p.as_bool();
      } else if (name == "zoom_step") {
        zoom_step = parse_zoom_step(p.as_int());
      } else if (name == "zoom_factor") {
        zoom_factor = parse_zoom_factor(p.as_double());
      } else if (name == "snapshot_dir") {
        change.snapshot_dir = parse_snapshot_dir(p.as_string());
      } else if (name == "record_min_free_mb") {
        change.min_free_mb = parse_record_min_free_mb(p.as_int());
      } else if (name == "record_dir_max_mb") {
        change.dir_max_mb = parse_record_dir_max_mb(p.as_int());
      } else if (name == "max_fps") {
        change.max_fps = parse_max_fps(p.as_double());
      } else if (name == "sinks") {
        change.sinks = sinks_from_parameter(p);
      } else if (kStartOnly.count(name)) {
        return refuse(name + " applies at start. Restart the node.");
      }
    } catch (const std::invalid_argument & e) {
      return refuse(e.what());
    } catch (const rclcpp::ParameterTypeException & e) {
      return refuse(name + "  " + e.what());
    }
  }
  if (!core_) {
    return result;
  }
  const std::string refusal = core_->apply(change);
  if (!refusal.empty()) {
    return refuse(refusal);
  }
  if (zoom_step) {
    zoom_step_ = *zoom_step;
  }
  if (zoom_factor) {
    zoom_factor_param_ = *zoom_factor;
  }
  return result;
}

sensor_msgs::msg::CameraInfo VideoNode::camera_info_for(uint32_t width, uint32_t height)
{
  const int64_t step = zoom_step_;
  if (calibration_) {
    if (!calibration_size_checked_ && (calibration_->width != width || calibration_->height != height)) {
      RCLCPP_WARN(get_logger(), "camera_info_path  %ux%u, image %ux%u. Calibrate at the image size.",
        calibration_->width, calibration_->height, width, height);
    }
    calibration_size_checked_ = true;
    const bool applied = calibration_applies(step);
    if (applied != calibration_published_) {
      calibration_published_ = applied;
      RCLCPP_INFO(get_logger(), "camera_info  calibration %s, zoom_step %lld", applied ? "on" : "off",
        static_cast<long long>(step));
    }
  }
  // Set at start only, so the pipeline thread reads it without a lock.
  const double factor = zoom_sub_ ? zoom_factor_.load() : zoom_factor_param_.load();
  return camera_info_at(calibration_ ? &*calibration_ : nullptr, step, width, height, config_.hfov_deg,
    config_.vfov_deg, factor);
}

rclcpp::Time VideoNode::sample_stamp(GstSample * sample, GstElement * sink)
{
  const rclcpp::Time now = this->now();
  GstBuffer * buffer = gst_sample_get_buffer(sample);
  const GstSegment * segment = gst_sample_get_segment(sample);
  if (!buffer || !segment || !GST_BUFFER_PTS_IS_VALID(buffer)) {
    return now;
  }
  const guint64 running = gst_segment_to_running_time(segment, GST_FORMAT_TIME,
      GST_BUFFER_PTS(buffer));
  GstClock * clock = gst_element_get_clock(sink);
  if (!clock || running == GST_CLOCK_TIME_NONE) {
    if (clock) {gst_object_unref(clock);}
    return now;
  }
  const GstClockTime clock_now = gst_clock_get_time(clock);
  gst_object_unref(clock);
  // Recomputed every frame against the pipeline clock, so drift never accumulates into the stamps.
  const GstClockTime captured = gst_element_get_base_time(sink) + running;
  const int64_t age = clock_now > captured ? static_cast<int64_t>(clock_now - captured) : 0;
  return now - rclcpp::Duration::from_nanoseconds(age);
}

void VideoNode::on_frame(GstSample * sample, GstElement * sink, const FrameInfo & frame)
{
  if (!rclcpp::ok()) {
    return;
  }
  if (frame.open != open_) {
    open_ = frame.open;
    calibration_size_checked_ = false;
  }
  const GstVideoInfo & vinfo = frame.info;
  GstBuffer * buffer = gst_sample_get_buffer(sample);
  const uint32_t width = GST_VIDEO_INFO_WIDTH(&vinfo);
  const uint32_t height = GST_VIDEO_INFO_HEIGHT(&vinfo);
  const rclcpp::Time stamp = sample_stamp(sample, sink);

  std_msgs::msg::Header header;
  header.stamp = stamp;
  header.frame_id = config_.frame_id;

  const size_t raw = image_pub_ ? image_pub_->get_subscription_count() : 0;
  const size_t compressed = compressed_pub_ ? compressed_pub_->getNumSubscribers() : 0;
  if (raw + compressed > 0) {
    uint32_t stride = GST_VIDEO_INFO_PLANE_STRIDE(&vinfo, 0);
    size_t offset = GST_VIDEO_INFO_PLANE_OFFSET(&vinfo, 0);
    if (GstVideoMeta * meta = gst_buffer_get_video_meta(buffer)) {
      stride = static_cast<uint32_t>(meta->stride[0]);
      offset = meta->offset[0];
    }
    const uint32_t pixel_bytes = GST_VIDEO_INFO_COMP_PSTRIDE(&vinfo, 0);
    const uint32_t row_bytes = width * (pixel_bytes ? pixel_bytes : 1);
    GstMapInfo map;
    if (!gst_buffer_map(buffer, &map, GST_MAP_READ)) {
      return;
    }
    // A buffer smaller than the geometry claims would read past the mapping.
    const size_t need = height ? offset + size_t(height - 1) * stride + row_bytes : 0;
    if (map.size < need) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kThrottleMs,
        "Buffer %zu B smaller than %zu B frame - dropped", map.size, need);
      gst_buffer_unmap(buffer, &map);
      return;
    }
    auto msg = std::make_unique<sensor_msgs::msg::Image>();
    msg->header = header;
    msg->height = height;
    msg->width = width;
    msg->encoding = frame.encoding;
    msg->is_bigendian = false;
    msg->step = row_bytes;
    const uint8_t * base = map.data + offset;
    if (stride == row_bytes) {
      msg->data.assign(base, base + size_t(row_bytes) * height);
    } else {
      msg->data.reserve(size_t(row_bytes) * height);
      for (uint32_t r = 0; r < height; ++r) {
        const uint8_t * row = base + size_t(r) * stride;
        msg->data.insert(msg->data.end(), row, row + row_bytes);
      }
    }
    gst_buffer_unmap(buffer, &map);
    if (compressed > 0) {
      compressed_pub_->publish(*msg);
    }
    if (raw > 0) {
      // The unique_ptr keeps the intra-process zero-copy path.
      image_pub_->publish(std::move(msg));
    }
  }
  if (camera_info_pub_) {
    sensor_msgs::msg::CameraInfo cam_info = camera_info_for(width, height);
    cam_info.header = header;
    camera_info_pub_->publish(cam_info);
  }
}

void VideoNode::on_packet(GstSample * sample, GstElement * sink)
{
  if (!packet_pub_ || !rclcpp::ok() || packet_pub_->get_subscription_count() == 0) {
    return;
  }
  GstBuffer * buffer = gst_sample_get_buffer(sample);
  GstMapInfo map;
  if (!buffer || !gst_buffer_map(buffer, &map, GST_MAP_READ)) {
    return;
  }
  // One access unit in Annex B, with the parameter sets before every key frame: the CompressedVideo contract.
  foxglove_msgs::msg::CompressedVideo msg;
  msg.timestamp = sample_stamp(sample, sink);
  msg.frame_id = config_.frame_id;
  msg.format = codec_name(config_.options.codec);
  msg.data.assign(map.data, map.data + map.size);
  gst_buffer_unmap(buffer, &map);
  packet_pub_->publish(msg);
}

}  // namespace skydroid_cam_video

RCLCPP_COMPONENTS_REGISTER_NODE(skydroid_cam_video::VideoNode)
