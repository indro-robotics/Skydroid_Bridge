#pragma once

#include <gst/gst.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <foxglove_msgs/msg/compressed_video.hpp>
#include <image_transport/loader_fwds.hpp>
#include <image_transport/publisher_plugin.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "skydroid_cam_video/parameters.hpp"
#include "skydroid_cam_video/stream_core.hpp"

namespace skydroid_cam_video
{

// Header stamps are capture time.
class VideoNode : public rclcpp::Node
{
public:
  explicit VideoNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~VideoNode() override;

private:
  void log(LogLevel level, const std::string & text);
  void create_interfaces();
  void on_frame(GstSample * sample, GstElement * sink, const FrameInfo & frame);
  void on_packet(GstSample * sample, GstElement * sink);
  rclcpp::Time sample_stamp(GstSample * sample, GstElement * sink);
  sensor_msgs::msg::CameraInfo camera_info_for(uint32_t width, uint32_t height);
  // Returns (accepted, reply message).
  std::pair<bool, std::string> set_record(bool on);
  void announce_refusal();
  rcl_interfaces::msg::SetParametersResult on_parameters(
    const std::vector<rclcpp::Parameter> & parameters);

  NodeConfig config_;
  std::atomic<int64_t> zoom_step_{0};
  // Factor of the last zoom_topic message, and of the zoom_factor parameter used without zoom_topic.
  std::atomic<double> zoom_factor_;
  std::atomic<double> zoom_factor_param_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  // The loader outlives the plugin it created.
  std::shared_ptr<image_transport::PubLoader> compressed_loader_;
  std::shared_ptr<image_transport::PublisherPlugin> compressed_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_pub_;
  rclcpp::Publisher<foxglove_msgs::msg::CompressedVideo>::SharedPtr packet_pub_;
  rclcpp::SubscriptionBase::SharedPtr zoom_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  // Read once at start; the bridge serves set_camera_info, so the node offers none.
  std::optional<sensor_msgs::msg::CameraInfo> calibration_;

  // A launch refusal sets record_host false before discovery, so no subscriber receives that event.
  rclcpp::Publisher<rcl_interfaces::msg::ParameterEvent>::SharedPtr refusal_events_;
  size_t refusal_matched_{0};
  rclcpp::TimerBase::SharedPtr refusal_timer_;

  // Pipeline thread only.
  uint64_t open_{0};
  bool calibration_size_checked_{false};
  // State of the last camera_info, so a zoom change logs only the switch.
  bool calibration_published_{true};

  std::unique_ptr<StreamCore> core_;
};

}  // namespace skydroid_cam_video
