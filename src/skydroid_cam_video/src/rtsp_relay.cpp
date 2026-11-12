#include <gst/gst.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <glib-unix.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "skydroid_cam_video/relay.hpp"

namespace
{

using skydroid_cam_video::RelayMount;

constexpr guint kMountPollMs = 1000;
constexpr guint kSessionCleanupS = 2;
// Each client and each preparing media takes a pool thread; a media waiting for its feed occupies one.
constexpr int kMaxThreads = 32;

void log_line(const char * level, const std::string & text)
{
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  std::fprintf(stderr, "[%s] [%lld.%09lld] [rtsp_relay]: %s\n", level, static_cast<long long>(ns / 1000000000),
    static_cast<long long>(ns % 1000000000), text.c_str());
}

struct Relay
{
  GMainLoop * loop{nullptr};
  GstRTSPServer * server{nullptr};
  GstRTSPMountPoints * mounts{nullptr};
  std::string mounts_path;
  // The file contents last applied or refused, so an unchanged file is not parsed again.
  std::string text;
  bool readable{false};
  bool read_once{false};
  std::vector<RelayMount> current;
};

bool read_file(const std::string & path, std::string & out)
{
  std::ifstream f(path, std::ios::binary);
  if (!f) {
    return false;
  }
  std::ostringstream s;
  s << f.rdbuf();
  out = s.str();
  return true;
}

void add_mount(Relay & r, const RelayMount & m)
{
  GstRTSPMediaFactory * factory = gst_rtsp_media_factory_new();
  gst_rtsp_media_factory_set_launch(factory, skydroid_cam_video::relay_launch(m).c_str());
  // Shared: a second pipeline on the mount's UDP port receives every datagram in place of the first.
  gst_rtsp_media_factory_set_shared(factory, TRUE);
  gst_rtsp_media_factory_set_suspend_mode(factory, GST_RTSP_SUSPEND_MODE_NONE);
  gst_rtsp_mount_points_add_factory(r.mounts, m.path.c_str(), factory);
  log_line("INFO", "Mount  " + m.path + "  udp " + skydroid_cam_video::kRelayFeedAddress + ":" +
    std::to_string(m.port) + " " + skydroid_cam_video::codec_name(m.codec));
}

void apply_mounts(Relay & r)
{
  std::string text;
  if (!read_file(r.mounts_path, text)) {
    if (r.readable || !r.read_once) {
      log_line("ERROR", "Mounts  " + r.mounts_path + " unreadable, serving " + std::to_string(r.current.size()) +
        " mounts. Restart the bridge.");
    }
    r.readable = false;
    r.read_once = true;
    return;
  }
  if (r.readable && text == r.text) {
    return;
  }
  r.readable = true;
  r.read_once = true;
  r.text = text;
  std::vector<RelayMount> next;
  try {
    next = skydroid_cam_video::parse_relay_mounts(text);
  } catch (const std::invalid_argument & e) {
    log_line("ERROR", "Mounts  " + r.mounts_path + " " + e.what() + ". Restart the bridge.");
    return;
  }
  for (const RelayMount & m : r.current) {
    if (std::find(next.begin(), next.end(), m) == next.end()) {
      gst_rtsp_mount_points_remove_factory(r.mounts, m.path.c_str());
      log_line("INFO", "Mount  " + m.path + "  removed");
    }
  }
  for (const RelayMount & m : next) {
    if (std::find(r.current.begin(), r.current.end(), m) == r.current.end()) {
      add_mount(r, m);
    }
  }
  r.current = next;
}

gboolean on_mount_poll(gpointer data)
{
  apply_mounts(*static_cast<Relay *>(data));
  return G_SOURCE_CONTINUE;
}

gboolean on_session_cleanup(gpointer data)
{
  GstRTSPSessionPool * pool = gst_rtsp_server_get_session_pool(static_cast<Relay *>(data)->server);
  // A client that disconnected without TEARDOWN keeps its session until the session timeout.
  gst_rtsp_session_pool_cleanup(pool);
  g_object_unref(pool);
  return G_SOURCE_CONTINUE;
}

gboolean on_stop(gpointer data)
{
  g_main_loop_quit(static_cast<GMainLoop *>(data));
  return G_SOURCE_REMOVE;
}

// EOF on a stdin pipe means the parent exited without stopping the relay.
gboolean on_stdin(gint fd, GIOCondition cond, gpointer data)
{
  char buf[256];
  if ((cond & G_IO_IN) && read(fd, buf, sizeof buf) > 0) {
    return G_SOURCE_CONTINUE;
  }
  return on_stop(data);
}

void on_client_closed(GstRTSPClient *, gpointer data)
{
  log_line("INFO", std::string("Client  ") + static_cast<const char *>(data) + "  closed");
}

void on_client_connected(GstRTSPServer *, GstRTSPClient * client, gpointer)
{
  GstRTSPConnection * conn = gst_rtsp_client_get_connection(client);
  const gchar * ip = conn ? gst_rtsp_connection_get_ip(conn) : nullptr;
  gchar * peer = g_strdup(ip ? ip : "unknown");
  log_line("INFO", std::string("Client  ") + peer + "  connected");
  g_signal_connect_data(client, "closed", G_CALLBACK(on_client_closed), peer,
    [](gpointer p, GClosure *) {g_free(p);}, static_cast<GConnectFlags>(0));
}

int usage(const std::string & why)
{
  log_line("FATAL", why + ". Run rtsp_relay --mounts <file> [--port <port>] [--address <address>].");
  return 2;
}

}  // namespace

int main(int argc, char ** argv)
{
  gst_init(&argc, &argv);
  Relay relay;
  int port = skydroid_cam_video::kRelayPort;
  std::string address = "0.0.0.0";
  for (int i = 1; i < argc; i += 2) {
    const std::string key = argv[i];
    if (i + 1 >= argc) {
      return usage("argument  " + key + " without a value");
    }
    const std::string value = argv[i + 1];
    if (key == "--mounts") {
      relay.mounts_path = value;
    } else if (key == "--address") {
      address = value;
    } else if (key == "--port") {
      char * end = nullptr;
      const long p = std::strtol(value.c_str(), &end, 10);
      if (value.empty() || *end != '\0' || p < 1 || p > 65535) {
        return usage("--port  '" + value + "' unsupported, expected 1 to 65535");
      }
      port = static_cast<int>(p);
    } else {
      return usage("argument  " + key + " unsupported");
    }
  }
  if (relay.mounts_path.empty()) {
    return usage("--mounts  absent");
  }

  relay.loop = g_main_loop_new(nullptr, FALSE);
  relay.server = gst_rtsp_server_new();
  const std::string service = std::to_string(port);
  gst_rtsp_server_set_address(relay.server, address.c_str());
  gst_rtsp_server_set_service(relay.server, service.c_str());
  GstRTSPThreadPool * pool = gst_rtsp_server_get_thread_pool(relay.server);
  gst_rtsp_thread_pool_set_max_threads(pool, kMaxThreads);
  g_object_unref(pool);
  relay.mounts = gst_rtsp_server_get_mount_points(relay.server);
  g_signal_connect(relay.server, "client-connected", G_CALLBACK(on_client_connected), nullptr);
  apply_mounts(relay);
  if (gst_rtsp_server_attach(relay.server, nullptr) == 0) {
    log_line("FATAL", "Relay  " + address + ":" + service + " not bound. Stop the process on port " + service +
      ".");
    return 1;
  }
  log_line("INFO", "Relay  rtsp://" + address + ":" + service + ", mounts " + relay.mounts_path);
  g_timeout_add(kMountPollMs, on_mount_poll, &relay);
  g_timeout_add_seconds(kSessionCleanupS, on_session_cleanup, &relay);
  g_unix_signal_add(SIGINT, on_stop, relay.loop);
  g_unix_signal_add(SIGTERM, on_stop, relay.loop);
  struct stat in;
  if (fstat(STDIN_FILENO, &in) == 0 && S_ISFIFO(in.st_mode)) {
    g_unix_fd_add(STDIN_FILENO, static_cast<GIOCondition>(G_IO_IN | G_IO_HUP | G_IO_ERR), on_stdin, relay.loop);
  }
  g_main_loop_run(relay.loop);
  log_line("INFO", "Relay  stopped");
  g_object_unref(relay.mounts);
  g_object_unref(relay.server);
  g_main_loop_unref(relay.loop);
  return 0;
}
