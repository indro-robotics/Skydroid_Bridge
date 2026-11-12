#include "skydroid_cam_video/camera_model.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "skydroid_cam_video/pipeline.hpp"

namespace skydroid_cam_video
{

sensor_msgs::msg::CameraInfo pinhole_info(uint32_t width, uint32_t height, double hfov_deg,
  double vfov_deg)
{
  sensor_msgs::msg::CameraInfo info;
  info.width = width;
  info.height = height;
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.0);
  if (!(hfov_deg > 0.0 && hfov_deg < 180.0 && vfov_deg > 0.0 && vfov_deg < 180.0) ||
    width == 0 || height == 0)
  {
    return info;
  }
  const double rad = M_PI / 180.0;
  const double fx = (width / 2.0) / std::tan(hfov_deg * rad / 2.0);
  const double fy = (height / 2.0) / std::tan(vfov_deg * rad / 2.0);
  const double cx = width / 2.0;
  const double cy = height / 2.0;
  info.k = {fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0};
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  info.p = {fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

sensor_msgs::msg::CameraInfo zoomed_info(const sensor_msgs::msg::CameraInfo & info, double factor)
{
  sensor_msgs::msg::CameraInfo out = info;
  if (!std::isfinite(factor) || factor <= 0.0) {
    return out;
  }
  out.k[0] *= factor;
  out.k[4] *= factor;
  out.p[0] *= factor;
  out.p[5] *= factor;
  return out;
}

double zoom_factor_from_cdr(const uint8_t * data, size_t size)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  // Encapsulation header: byte 1 is 0 for big endian CDR and 1 for little endian.
  if (!data || size < 4 || data[0] != 0 || data[1] > 1) {
    return nan;
  }
  const bool little = data[1] == 1;
  const uint8_t * body = data + 4;
  const size_t n = size - 4;
  auto u32 = [&](size_t at) {
      uint32_t v = 0;
      for (int i = 0; i < 4; ++i) {
        const uint32_t b = body[at + i];
        v |= little ? b << (8 * i) : b << (8 * (3 - i));
      }
      return v;
    };
  // Header: int32 sec, uint32 nanosec, string frame_id (uint32 length with the terminator, bytes).
  size_t at = 8;
  if (n < at + 4) {
    return nan;
  }
  const uint32_t len = u32(at);
  at += 4 + len;
  at = (at + 3) & ~size_t(3);
  // int32 step, int32 step_max, float32 factor.
  at += 8;
  if (n < at + 4) {
    return nan;
  }
  const uint32_t bits = u32(at);
  float factor;
  std::memcpy(&factor, &bits, sizeof(factor));
  return static_cast<double>(factor);
}

int64_t parse_zoom_step(int64_t value)
{
  return parse_bounded("zoom_step", value, -1);
}

double parse_zoom_factor(double value)
{
  if (!std::isnan(value) && !(std::isfinite(value) && value > 0.0)) {
    char text[96];
    std::snprintf(text, sizeof(text), "zoom_factor  %g, expected above 0", value);
    throw std::invalid_argument(text);
  }
  return value;
}

bool calibration_applies(int64_t zoom_step)
{
  return zoom_step == 0;
}

sensor_msgs::msg::CameraInfo camera_info_at(const sensor_msgs::msg::CameraInfo * calibration,
  int64_t zoom_step, uint32_t width, uint32_t height, double hfov_deg, double vfov_deg,
  double zoom_factor)
{
  if (calibration && calibration_applies(zoom_step)) {
    return *calibration;
  }
  return zoomed_info(pinhole_info(width, height, hfov_deg, vfov_deg), zoom_factor);
}

}  // namespace skydroid_cam_video
