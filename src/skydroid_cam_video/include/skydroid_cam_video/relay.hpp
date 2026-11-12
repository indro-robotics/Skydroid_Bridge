#pragma once

#include <string>
#include <vector>

#include "skydroid_cam_video/pipeline.hpp"

namespace skydroid_cam_video
{

constexpr int kRelayPort = 8554;
constexpr const char * kRelayFeedAddress = "127.0.0.1";

// One stream the relay serves: the RTSP path and the loopback port its video node sends RTP to.
struct RelayMount
{
  std::string path;
  int port{0};
  Codec codec{Codec::H264};

  bool operator==(const RelayMount & o) const
  {
    return path == o.path && port == o.port && codec == o.codec;
  }
};

// One mounts file line, <path> <port> <codec>, path /<camera>/<stream>; throws std::invalid_argument naming the line.
RelayMount parse_relay_mount(const std::string & line);

// Every mount of a mounts file; blank and # lines skipped; a path or port listed twice throws.
std::vector<RelayMount> parse_relay_mounts(const std::string & text);

// Media of one mount: the loopback RTP depayloaded and payloaded again, so a video node restart keeps every client.
std::string relay_launch(const RelayMount & m);

}  // namespace skydroid_cam_video
