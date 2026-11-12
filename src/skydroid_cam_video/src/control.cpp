#include "skydroid_cam_video/control.hpp"

#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace skydroid_cam_video
{

namespace
{

constexpr size_t kRequestMax = 4096;
constexpr int kIoTimeoutS = 5;

std::vector<std::string> words(const std::string & line)
{
  std::vector<std::string> out;
  std::istringstream in(line);
  for (std::string w; in >> w; ) {
    out.push_back(w);
  }
  return out;
}

std::vector<std::string> fields(const std::string & line)
{
  std::vector<std::string> out;
  size_t start = 0;
  for (size_t tab = line.find('\t'); ; tab = line.find('\t', start)) {
    out.push_back(line.substr(start, tab == std::string::npos ? std::string::npos : tab - start));
    if (tab == std::string::npos) {
      break;
    }
    start = tab + 1;
  }
  while (!out.empty() && !out.back().empty() && out.back().back() == '\r') {
    out.back().pop_back();
  }
  return out;
}

std::optional<int64_t> whole_number(const std::string & text)
{
  if (text.empty() || text.size() > 12 || text.find_first_not_of("0123456789") != std::string::npos) {
    return std::nullopt;
  }
  return std::stoll(text);
}

ControlRequest invalid(const std::string & why)
{
  ControlRequest r;
  r.error = why;
  return r;
}

ControlRequest parse_field_request(const std::string & line)
{
  const auto f = fields(line);
  ControlRequest r;
  size_t first = 0;
  if (f.size() >= 2 && f[0] == "record_host" && f[1] == "true") {
    r.op = ControlRequest::Op::Record;
    r.value = true;
    first = 2;
  } else if (f.size() >= 2 && f[0] == "record_host" && f[1] == "false") {
    r.op = ControlRequest::Op::Record;
    first = 2;
  } else if (!f.empty() && f[0] == "snapshot") {
    r.op = ControlRequest::Op::Snapshot;
    first = 1;
  } else {
    return r;
  }
  for (size_t i = first; i < f.size(); ++i) {
    const size_t eq = f[i].find('=');
    const std::string key = f[i].substr(0, eq);
    const std::string value = eq == std::string::npos ? "" : f[i].substr(eq + 1);
    if (eq == std::string::npos || value.empty()) {
      return invalid("control  field '" + f[i] + "' has no value. Send key=value fields.");
    }
    if (value.find_first_of("\"%\n\r") != std::string::npos) {
      return invalid("control  " + key + " contains \", %, CR or LF. Send " + key + " without them.");
    }
    const bool record = r.op == ControlRequest::Op::Record;
    if (record && key == "stem") {
      r.stem = value;
    } else if (!record && key == "path") {
      r.path = value;
    } else if (key == "cap_dir") {
      r.cap_dir = value;
    } else if (record && key == "format") {
      r.format = value;
    } else if ((record && key == "segment_s") || key == "min_free_mb" || key == "max_mb") {
      const auto n = whole_number(value);
      if (!n) {
        return invalid("control  " + key + " '" + value + "' not a whole number of 0 or more.");
      }
      (key == "segment_s" ? r.segment_s : key == "min_free_mb" ? r.min_free_mb : r.max_mb) = *n;
    } else {
      return invalid("control  field " + key + " unknown. Send stem, cap_dir, segment_s, format, "
               "min_free_mb, max_mb for a record start, path, cap_dir, min_free_mb, max_mb for a snapshot.");
    }
  }
  if (r.op == ControlRequest::Op::Record && !r.value && first != f.size()) {
    return invalid("control  record_host false takes no field. Send record_host false.");
  }
  return r;
}

void set_timeouts(int fd)
{
  timeval tv{};
  tv.tv_sec = kIoTimeoutS;
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
}

bool peer_allowed(int fd)
{
  ucred cred{};
  socklen_t len = sizeof(cred);
  if (getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &len) != 0) {
    return false;
  }
  return cred.uid == geteuid() || cred.uid == 0;
}

}  // namespace

ControlRequest parse_control_request(const std::string & line)
{
  ControlRequest r;
  if (line.find('\t') != std::string::npos) {
    return parse_field_request(line);
  }
  const auto w = words(line);
  if (w.size() == 1 && w[0] == "status") {
    r.op = ControlRequest::Op::Status;
  } else if (w.size() == 1 && w[0] == "snapshot") {
    r.op = ControlRequest::Op::Snapshot;
  } else if (w.size() == 2 && w[0] == "record_host" && (w[1] == "true" || w[1] == "false")) {
    r.op = ControlRequest::Op::Record;
    r.value = w[1] == "true";
  }
  return r;
}

std::string json_string(const std::string & s)
{
  std::string out = "\"";
  for (const char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char esc[8];
          std::snprintf(esc, sizeof(esc), "\\u%04x", static_cast<unsigned char>(c));
          out += esc;
        } else {
          out += c;
        }
    }
  }
  return out + "\"";
}

ControlServer::ControlServer(const std::string & name, Handler handler)
: name_(name), handler_(std::move(handler))
{
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  const bool abstract = !name.empty() && name[0] == '@';
  if (name.size() < 2 || name.size() >= sizeof(addr.sun_path) || (!abstract && name[0] != '/')) {
    throw std::runtime_error("control_socket  '" + name + "' unsupported, expected @<name> or an absolute path "
            "under " + std::to_string(sizeof(addr.sun_path)) + " bytes");
  }
  std::memcpy(addr.sun_path, name.data(), name.size());
  const socklen_t len = static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + name.size() + (abstract ? 0 : 1));
  if (abstract) {
    addr.sun_path[0] = '\0';
  } else {
    struct stat st{};
    if (lstat(name.c_str(), &st) == 0 && S_ISSOCK(st.st_mode)) {
      // A refused connect marks a stale file; a file a running node listens on is kept, and bind fails with EADDRINUSE.
      const int probe = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
      if (probe >= 0 && connect(probe, reinterpret_cast<sockaddr *>(&addr), len) != 0 && errno == ECONNREFUSED) {
        unlink(name.c_str());
      }
      if (probe >= 0) {
        close(probe);
      }
    }
  }
  fd_ = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd_ < 0 || bind(fd_, reinterpret_cast<sockaddr *>(&addr), len) != 0 ||
    (!abstract && chmod(name.c_str(), 0600) != 0) || listen(fd_, 8) != 0)
  {
    const std::string why = std::strerror(errno);
    if (fd_ >= 0) {
      close(fd_);
      fd_ = -1;
    }
    throw std::runtime_error("control_socket  " + name + " " + why);
  }
  thread_ = std::thread(&ControlServer::accept_loop, this);
}

ControlServer::~ControlServer()
{
  stop();
}

void ControlServer::stop()
{
  if (stopping_.exchange(true)) {
    return;
  }
  if (fd_ >= 0) {
    shutdown(fd_, SHUT_RDWR);
  }
  if (thread_.joinable()) {
    thread_.join();
  }
  if (fd_ >= 0) {
    close(fd_);
    fd_ = -1;
    if (name_[0] == '/') {
      unlink(name_.c_str());
    }
  }
  // The handlers reference this object; each ends within its socket timeouts and the request it serves.
  std::unique_lock<std::mutex> lock(mutex_);
  idle_.wait(lock, [this]() {return active_ == 0;});
}

void ControlServer::accept_loop()
{
  while (!stopping_) {
    pollfd p{fd_, POLLIN, 0};
    const int ready = poll(&p, 1, -1);
    if (ready <= 0 || !(p.revents & POLLIN)) {
      continue;
    }
    const int conn = accept4(fd_, nullptr, nullptr, SOCK_CLOEXEC);
    if (conn < 0) {
      continue;
    }
    if (!peer_allowed(conn)) {
      close(conn);
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_++;
    }
    std::thread([this, conn]() {
        serve(conn);
        close(conn);
        std::lock_guard<std::mutex> lock(mutex_);
        active_--;
        idle_.notify_all();
      }).detach();
  }
}

void ControlServer::serve(int fd)
{
  set_timeouts(fd);
  std::string line;
  char buf[512];
  while (line.find('\n') == std::string::npos && line.size() < kRequestMax) {
    const ssize_t n = recv(fd, buf, sizeof(buf), 0);
    if (n <= 0) {
      break;
    }
    line.append(buf, static_cast<size_t>(n));
  }
  line = line.substr(0, line.find('\n'));
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  const std::string reply = handler_(line) + "\n";
  size_t sent = 0;
  while (sent < reply.size()) {
    const ssize_t n = send(fd, reply.data() + sent, reply.size() - sent, MSG_NOSIGNAL);
    if (n <= 0) {
      return;
    }
    sent += static_cast<size_t>(n);
  }
}

}  // namespace skydroid_cam_video
