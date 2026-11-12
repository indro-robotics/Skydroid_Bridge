#pragma once

#include <cstddef>
#include <cstdint>

#include <sensor_msgs/msg/camera_info.hpp>

namespace skydroid_cam_video
{

// Zero distortion; the pinhole matrix of the frame when both fields of view lie between 0 and 180 degrees, else zero.
sensor_msgs::msg::CameraInfo pinhole_info(uint32_t width, uint32_t height, double hfov_deg,
  double vfov_deg);

// Focal lengths multiplied by the zoom factor; a non-finite or non-positive factor leaves the model unchanged.
sensor_msgs::msg::CameraInfo zoomed_info(const sensor_msgs::msg::CameraInfo & info, double factor);

// The factor field of a CDR-serialized skydroid_msgs/msg/ZoomState; NaN when the buffer is malformed.
double zoom_factor_from_cdr(const uint8_t * data, size_t size);

// -1 marks the step unknown; a lower value throws std::invalid_argument naming zoom_step.
int64_t parse_zoom_step(int64_t value);

// NaN marks the factor unknown, which scales by 1; any other value not above 0 throws std::invalid_argument naming zoom_factor.
double parse_zoom_factor(double value);

// A calibration holds only for the unzoomed image it was taken at.
bool calibration_applies(int64_t zoom_step);

// The calibration when it applies at zoom_step, else the pinhole model of the frame scaled by the zoom factor.
sensor_msgs::msg::CameraInfo camera_info_at(const sensor_msgs::msg::CameraInfo * calibration,
  int64_t zoom_step, uint32_t width, uint32_t height, double hfov_deg, double vfov_deg,
  double zoom_factor);

}  // namespace skydroid_cam_video
