# Stamp of the status sample.
std_msgs/Header header
# True while the camera answers on its TOP port.
bool connected
# Camera model as reported by MOD.
string model
# Firmware version string as reported by VER.
string firmware
# Hardware version string as reported by HWV.
string hardware
# Gimbal version as the raw AT+VER -? reply text; empty when unread.
string gimbal_version
# Camera UID as reported by UID, hex.
string uid
# Camera IPv4 address the bridge reaches it on.
string ip
# Every stream of the profile with its relay and camera RTSP URLs.
CameraStream[] streams
# True while the camera records.
bool recording
# s elapsed in the current recording; 0 when idle.
float32 recording_time_s
# Recording state of the card and host targets.
RecordingState record
# True when an SD card is present.
bool sd_present
# MB total SD card capacity.
uint32 sd_total_mb
# MB free SD card space.
uint32 sd_free_mb
# Photos taken since the bridge started.
uint32 image_count
# True while interval capture runs.
bool interval_capture_active
# s between interval captures; 0 when idle.
float32 interval_s
# us exposure time as reported by IET; -1 when unknown.
int32 exposure_us
# Last camera fault or failed operator action; empty when none.
string last_error
