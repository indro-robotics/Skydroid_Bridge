#include "skydroid_cam_video/relay.hpp"

#include <set>
#include <sstream>
#include <stdexcept>

namespace skydroid_cam_video
{

namespace
{

bool segment_ok(const std::string & s)
{
  if (s.empty()) {
    return false;
  }
  for (const char c : s) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_';
    if (!ok) {
      return false;
    }
  }
  return true;
}

bool path_ok(const std::string & path)
{
  if (path.size() < 4 || path[0] != '/') {
    return false;
  }
  const auto slash = path.find('/', 1);
  return slash != std::string::npos && segment_ok(path.substr(1, slash - 1)) && segment_ok(path.substr(slash + 1));
}

}  // namespace

RelayMount parse_relay_mount(const std::string & line)
{
  std::istringstream in(line);
  std::string port, codec, extra;
  RelayMount m;
  in >> m.path >> port >> codec;
  if ((in >> extra) || !path_ok(m.path) || !parse_port(port, m.port) || (codec != "h264" && codec != "h265")) {
    throw std::invalid_argument("mount  '" + line + "' unsupported, expected /<camera>/<stream> <port> h264|h265");
  }
  m.codec = parse_codec(codec);
  return m;
}

std::vector<RelayMount> parse_relay_mounts(const std::string & text)
{
  std::vector<RelayMount> out;
  std::set<std::string> paths;
  std::set<int> ports;
  std::istringstream in(text);
  for (std::string line; std::getline(in, line); ) {
    const auto start = line.find_first_not_of(" \t\r");
    if (start == std::string::npos || line[start] == '#') {
      continue;
    }
    while (!line.empty() && (line.back() == '\r' || line.back() == ' ' || line.back() == '\t')) {
      line.pop_back();
    }
    RelayMount m = parse_relay_mount(line.substr(start));
    if (!paths.insert(m.path).second) {
      throw std::invalid_argument("mount  " + m.path + " repeated, list each path once");
    }
    if (!ports.insert(m.port).second) {
      throw std::invalid_argument("mount  port " + std::to_string(m.port) + " repeated, give each stream its own port");
    }
    out.push_back(m);
  }
  return out;
}

std::string relay_launch(const RelayMount & m)
{
  const std::string codec = codec_name(m.codec);
  std::ostringstream s;
  s << "( udpsrc address=" << kRelayFeedAddress << " port=" << m.port << " buffer-size=" << kUdpBufferSize
    << " caps=\"application/x-rtp,media=video,clock-rate=90000,encoding-name="
    << (m.codec == Codec::H264 ? "H264" : "H265") << ",payload=96\""
    << " ! rtp" << codec << "depay ! " << codec << "parse config-interval=-1"
    << " ! rtp" << codec << "pay name=pay0 pt=96 config-interval=1 )";
  return s.str();
}

}  // namespace skydroid_cam_video
