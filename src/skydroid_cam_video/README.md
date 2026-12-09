# skydroid_cam_video

The skydroid_cam_video package runs one GStreamer pipeline per camera stream: it pulls the stream once from the camera, publishes the decoded frames as ROS images and the encoded video for Foxglove, sends the stream over RTP to the relay server and the forwarding targets and records it to host files, all without transcoding.

- `video_node`: executable, one process per stream; the bridge starts and supervises it, with ROS or, as `video_node --no-ros`, without any ROS entity.
- `rtsp_relay`: executable, the relay server that re-serves every stream the bridge pulls at `rtsp://<host-address>:8554/<camera>/<stream>`.
- `skydroid_cam_video::VideoNode`: the same node as a composable component.
- `stream_probe`: executable that subscribes to one output topic and prints its rate, size and format.
- `launch/video.launch.py`: starts one node by hand.

## Run

A node started by hand takes the parameters below in this form.

```
ros2 run skydroid_cam_video video_node --ros-args -p url:=rtsp://<camera-ip>:554/stream=1 -p camera_topic:=skydroid/<camera>/visible
```

The launch file takes `url`, `stream_encoding`, `output_encoding`, `camera_topic`, `frame_id`, `camera_info_path`, `max_fps`, `reliable` and the `record_` parameters except `record_stem` as launch arguments of the same name, with `raw` and `compressed` for `publish_raw` and `publish_compressed` and `name` for the node name.

```
ros2 launch skydroid_cam_video video.launch.py url:=rtsp://<camera-ip>:554/stream=1 camera_topic:=skydroid/<camera>/visible
```

Without ROS the node takes the same parameters as `-p <parameter>:=<value>` after `--no-ros`; it publishes no image and no `packets` and serves only the RTP sinks, the host recording and the control socket. It refuses to start on an unknown parameter name, on `gst_pipeline` and without a sink.

```
ros2 run skydroid_cam_video video_node --no-ros -p url:=rtsp://<camera-ip>:554/stream=1 -p camera_topic:=skydroid/<camera>/visible -p sinks:="['udp://127.0.0.1:5600']"
```

## Parameters

Every parameter is read at start. `sinks` and `record_host` also apply at runtime and restart the pipeline; `max_fps`, `record_min_free_mb`, `record_dir_max_mb`, `snapshot_dir`, `zoom_step` and `zoom_factor` apply at runtime without a restart.

| Parameter | Default | Function |
|---|---|---|
| `gst_pipeline` | empty | full pipeline ending in `appsink`; set, it replaces the pipeline built from the parameters below |
| `url` | empty | `rtsp://<camera-ip>:<port>/<path>`, or `udp://<bind-address>:<port>` for raw RTP |
| `stream_encoding` | `h264` | `h264` or `h265` |
| `rtsp_transport` | `tcp` | `tcp`, `udp` or `auto` |
| `latency_ms` | `0` | packet reorder window |
| `output_encoding` | `bgr8` | `bgr8`, `rgb8`, `mono8` or `bgra8` |
| `camera_topic` | `camera` | topic root of every topic; its last two segments name the camera and the stream in file names |
| `frame_id` | `camera_frame` | header frame |
| `camera_info_path` | empty | calibration file, `file:///<path>.yaml` or an absolute path; applies at `zoom_step` 0 only |
| `hfov_deg`, `vfov_deg` | `0.0` | pinhole model when no calibration applies; both required |
| `zoom_topic` | empty | `skydroid_msgs/ZoomState` topic; its zoom factor scales the pinhole model in place of `zoom_factor` |
| `zoom_step` | `0` | zoom step of the camera; any step other than 0 publishes the pinhole model; `-1` marks the step unknown |
| `zoom_factor` | unset | zoom factor above 0 that scales the pinhole model while `zoom_topic` is empty; unset scales by 1 |
| `encoding` | empty | ROS encoding override; the encoding of the frame format by default |
| `reliable` | `false` | RELIABLE image topics; `false` is BEST_EFFORT |
| `internal_retries` | `1` | in-place reopens before the process exits for the bridge to restart it |
| `stall_deadline_s` | `5.0` | seconds without a frame before a reopen |
| `frame_timeout_s` | `5.0` | seconds to the first frame of each open |
| `publish_raw` | `true` | decodes and publishes `image_raw` and `camera_info` |
| `publish_compressed` | `true` | decodes and publishes `image_raw/compressed` and `camera_info` |
| `publish_camera_info` | `true` | publishes `camera_info` while an image output decodes; `false` publishes none |
| `max_fps` | `0.0` | highest rate of the image topics, fps; `0.0` publishes every frame; `packets` is never decimated |
| `packets` | `false` | publishes the encoded video for Foxglove |
| `sinks` | `[]` | RTP targets, `udp://<host>:<port>` each, every host:port once; unicast, broadcast or a multicast group |
| `multicast_ttl` | `1` | hop limit of a multicast sink, 1 to 255; raise it when a router is between the host and the receiver |
| `snapshot_dir` | empty | absolute photo folder; `~/skydroid_media/<camera>/pictures/` by default |
| `record_host` | `false` | records the stream to segment files on the host |
| `record_dir` | empty | absolute recording folder; `~/skydroid_media/<camera>/videos/` by default |
| `record_stem` | empty | absolute path of the series a start recording writes, without index and extension, inside the media folder; a series in `record_dir` by default |
| `record_segment_s` | `0` | segment length, 0 to 3600 s; each segment ends on a key frame; `0` writes one file per pipeline open |
| `record_format` | `mp4` | `mp4` or `mkv` |
| `record_min_free_mb` | `500` | free space the media folder needs to start and keep recording; `0` disables the check |
| `record_cap_dir` | empty | absolute media folder the cap measures, `record_dir` or a folder above it; by default the parent of `record_dir`, or `~/skydroid_media/` with `record_dir` empty |
| `record_dir_max_mb` | `0` | size cap of the media folder (see `record_cap_dir`); `0` disables the cap |
| `control_socket` | empty | local socket, `@<name>` or an absolute path, that answers the requests of the control socket section; one that cannot open stops the node at start |

The node refuses to start on an invalid value and logs the parameter at FATAL. A node with `publish_raw`, `publish_compressed` and `packets` false and no sink refuses to start. The node decodes only while `publish_raw` or `publish_compressed` is true, on the Jetson hardware decoder, and decodes in software when the hardware decoder is absent, fails to open or produces no frame.

> The hardware decoder rejects 4:4:4 streams; the node logs `Decoder: software` and keeps streaming.

## Topics

Topic names are absolute under `/<camera_topic>`; the node namespace does not apply. Every topic keeps the last 5 messages and is BEST_EFFORT unless `reliable` is true; a subscriber that requests RELIABLE receives nothing from a BEST_EFFORT topic.

| Name | Type | Content |
|---|---|---|
| `image_raw` | `sensor_msgs/Image` | decoded frames, stamped at capture, at up to `max_fps`; only with `publish_raw` |
| `image_raw/compressed` | `sensor_msgs/CompressedImage` | JPEG, encoded only while subscribed, at up to `max_fps`; only with `publish_compressed` |
| `camera_info` | `sensor_msgs/CameraInfo` | one per frame within `max_fps`: the calibration at `zoom_step` 0, else the pinhole model of the fields of view, or without them a zero camera matrix of the frame size, both with zero distortion; only with `publish_camera_info` |
| `packets` | `foxglove_msgs/CompressedVideo` | one Annex B access unit per message, `format` `h264` or `h265`, parameter sets before every key frame, stamped at capture, `frame_id` from the parameter; sent only while subscribed; only with `packets` and ROS |

## Viewing the outputs

Each output has its own reader.

| Output | Reader |
|---|---|
| `image_raw`, `image_raw/compressed` | any ROS image viewer, or the Foxglove Image panel |
| `packets` | the Foxglove Image panel; the picture starts at the next key frame |
| relay server | any RTSP player at `rtsp://<host-address>:8554/<camera>/<stream>` |
| sink | QGC, or a GStreamer receiver of [Sink and relay receivers](#sink-and-relay-receivers); RTP payload type 96, a receiver joins mid-stream |

> Two sinks to one host:port interleave two RTP streams and the receiver shows a corrupt picture. The node refuses a repeated sink; a visible and a thermal stream to one receiver use different ports.

This command plays one relay stream with ffplay over TCP.

```
ffplay -rtsp_transport tcp rtsp://<host-address>:8554/<camera>/visible
```

`stream_probe` subscribes to one topic for a number of seconds and prints one line; it waits up to 15 s for the first message, or the wait given after the seconds, and exits with status 1 when none arrives. It subscribes BEST_EFFORT, or RELIABLE with `PROBE_RELIABLE=1` set.

```
ros2 run skydroid_cam_video stream_probe image /skydroid/<camera>/visible/image_raw 5
ros2 run skydroid_cam_video stream_probe compressed /skydroid/<camera>/visible/image_raw/compressed 5
ros2 run skydroid_cam_video stream_probe packets /skydroid/<camera>/visible/packets 5
ros2 run skydroid_cam_video stream_probe info /skydroid/<camera>/visible/camera_info 5
ros2 run skydroid_cam_video stream_probe publishers /skydroid/<camera>/visible/image_raw 2
```

| Mode | Line |
|---|---|
| `image` | `count`, `fps`, `width`, `height`, `step`, `encoding`, `mean_byte` (0 on a black picture) and `stamp_age_ms` |
| `compressed`, `packets` | `count`, `rate`, `format`, `nonempty` messages and `stamp_age_ms` |
| `info` | `count`, `rate`, `width`, `height`, `fx` and `fy` |
| `publishers` | the publisher count after the discovery wait |

## Control socket

The control socket answers one request line per connection with one JSON line, with or without ROS; a peer running as another user, root excepted, is refused. Any other request is answered with `ok` false and a `message` naming the accepted requests.

| Request | Reply |
|---|---|
| `status` | `ok` and the status fields below |
| `record_host true`, `record_host false` | `ok`, `message` (`Record host  <dir>`, `Record host  off` or the refusal) and `record_seq` |
| `record_host` TAB `true` TAB fields | a start into the series the fields name; the reply as above |
| `record_host` TAB `false` | a stop; the reply as above |
| `snapshot` | `ok` and `message`: the JPEG path or the refusal |
| `snapshot` TAB fields | a snapshot written to the path the fields name; the reply as above |

| Status field | Content |
|---|---|
| `units` | access units received from the camera |
| `decoded`, `frames` | frames decoded and frames published |
| `record_host` | true while recording |
| `record_seq` | recording starts of the process |
| `record_stop` | the line the node last ended or refused a recording with |
| `record_dir`, `record_stem` | the recording folder, and the series being written or empty while none runs |
| `decoder` | `hardware`, `software` or `none` |
| `codec` | codec of the stream |
| `width`, `height`, `fps` | the stream's own values, 0 until the stream states them |
| `rate` | access units per second over the last 5 s, 0 when none arrived for 10 s |

Fields are `key=value`, tab separated, each optional. A record start takes `stem` (absolute path of the series without index and extension), `cap_dir` (the media folder), `segment_s`, `format`, `min_free_mb` and `max_mb`; a snapshot takes `path` (absolute `.jpg` path), `cap_dir`, `min_free_mb` and `max_mb`. A value containing `"` or `%`, an unknown field and a field without a value are refused.

A bare `record_host true` records into the start parameters, and a start while recording keeps the running series.

A snapshot writes the last decoded frame at the stream's full size as JPEG, to the path the request names or into `snapshot_dir` as `<camera>_<YYYYmmdd_HHMMSS>_<mmm>_<stream>.jpg`. A snapshot is refused while the folder has less than `record_min_free_mb` free, while the folder is inside the media folder and that folder is at `record_dir_max_mb`, and when the named path exists.

## Relay server

The relay server `rtsp_relay` serves each camera stream at `rtsp://<host-address>:8554/<camera>/<stream>` to any number of clients, from the RTP its video node sends to a loopback port, so the camera has one session per stream regardless of the number of clients.

```
ros2 run skydroid_cam_video rtsp_relay --mounts <file> --port 8554 --address 0.0.0.0
```

`--mounts` is required; `--port` defaults to 8554 and `--address` to `0.0.0.0`. A missing or unsupported argument ends the relay with status 2 and a FATAL line naming the argument.

Each line of the mounts file names one stream as `/<camera>/<stream> <port> <codec>`: the loopback port its video node sends to, and `h264` or `h265`. Camera and stream names contain only letters, digits and underscores; each path and each port appear once; blank lines and lines starting with `#` are skipped. The relay reads the file every second and adds or removes the mounts that changed; the clients of the other mounts keep their sessions, and a video node restart keeps every client of its stream.

| Line | Meaning |
|---|---|
| `Relay  rtsp://<address>:<port>, mounts <file>` | the relay listens |
| `Mount  <path>  udp 127.0.0.1:<port> <codec>` | a stream is served |
| `Mount  <path>  removed` | a stream was removed from the mounts file |
| `Client  <ip>  connected` | a client opened a session |
| `Client  <ip>  closed` | a client closed its session |
| `Mounts  <file> unreadable, serving <n> mounts. Restart the bridge.` | the mounts file is missing or unreadable; the served mounts remain |
| `Mounts  <file> <reason>. Restart the bridge.` | the mounts file contains a refused line; the served mounts remain |
| `Relay  <address>:<port> not bound. Stop the process on port <port>.` | another process is bound to the port; the relay exits with status 1 |
| `Relay  stopped` | SIGINT or SIGTERM ended the relay; it exits with status 0 |

## Host recording

The node writes the camera stream, without transcoding, as consecutive segment files named `<stem>_<nnn>.<record_format>`, `<nnn>` from `000` and past any existing file of the same stem; with `record_segment_s` `0` each pipeline open writes one such file, and a stream failure that reopens the pipeline starts a new file. A start names its stem in its request, else `record_stem` sets it, else the node names the series `<camera>_<YYYYmmdd_HHMMSS>_<stream>` in `record_dir` at each pipeline open, after the local time and the last two segments of `camera_topic`. A start or a stop restarts the pipeline, so the image topics pause for about a second.

The node refuses to start a recording while the folder has less than `record_min_free_mb` free, and stops a running recording within 5 s of the free space falling under it; both cases log the folder, its free space and the limit. A refusal at start leaves the stream running with `record_host` false.

The media folder is `record_cap_dir`, else the parent of `record_dir`, or `~/skydroid_media/` when both are empty. With `record_dir_max_mb` set, the node refuses to start a recording while the files under the media folder total the cap or more, and stops a running recording within 5 s of the close of the segment that crosses the cap, or with `record_segment_s` `0` within 5 s of the crossing; that segment remains playable. Both cases log the media folder, its use and the cap.

> A split mp4 segment is readable only once closed by a stop, a segment boundary, SIGINT or a stream failure; a recording error, a crash or a power loss leaves the open segment unreadable. After any of these an unsplit mp4 remains readable up to the last whole second on disk and an `mkv` file up to its last write.

## Log lines and exit

The node logs one line per event below.

| Line | Meaning |
|---|---|
| `Pipeline  open, <pipeline>` | the pipeline is PLAYING |
| `Decoder: hardware` or `Decoder: software` | decoder of this open |
| `image_raw  <w>x<h> <format>, encoding <enc>` | first frame of this open |
| `Pipeline  unparsable, <reason>. ...` | an element is missing or the string is malformed |
| `Pipeline  start failed. ...` | the source refused to start |
| `gst_pipeline  no appsink. ...` | a `gst_pipeline` without `appsink` |
| `Pipeline  bus error, <reason>, <detail>` | the stream failed |
| `appsink caps  <caps>, expected raw video. ...` | the frame format is not video; the process exits |
| `Pipeline  stalled, no sample for <n> s, deadline <n> s` | no frame within `frame_timeout_s` or `stall_deadline_s` |
| `Open failed - internal reopen <n>/<max>` | an open failed; the node opens again in place |
| `Stream lost - internal reopen <n>/<max>` | an in-place reopen |
| `Decoder software, hardware decoder produced no frame` | the decoder fallback; the first one is not counted as a reopen |
| `Decoder software, hardware decoder absent` | no hardware decoder on the host; every open decodes in software |
| `Decoder software, hardware pipeline failed to open` | the hardware pipeline did not open; the node opens again in software without counting a reopen |
| `Pipeline EOS.` | the source ended the stream; the node reopens as for a lost stream |
| `QoS: <qos>` | `RELIABLE` or `BEST_EFFORT` image topics, at start |
| `image_raw/compressed  not published, <reason>. ...` | the compressed image plugin is not installed; `image_raw` still publishes |
| `Buffer <n> B smaller than <m> B frame - dropped` | a frame shorter than its size; throttled to one line per 5 s |
| `hfov_deg  <h>, vfov_deg <v>, expected both above 0 or neither. Set the other field of view.` | only one field of view is set |
| `zoom_topic <topic> ignored: <reason>` | the zoom topic could not be subscribed |
| `internal_retries  <n> exhausted, exiting` | the process exits with status 1 |
| `image_raw  encoding empty, gst format <format> has no ROS encoding. Set encoding.` | frames are published with an empty encoding |
| `sinks  <list>` | `sinks` changed; the pipeline restarts without counting a reopen |
| `camera_info_path  <url> loaded` | the calibration is read |
| `camera_info_path  <url> unreadable, publishing the default camera_info. ...` | the calibration file is missing or malformed |
| `camera_info_path  empty, publishing the default camera_info` | no calibration file is set |
| `camera_info_path  <w>x<h>, image <w>x<h>. Calibrate at the image size.` | the calibration size differs from the stream; once per open |
| `camera_info  calibration off, zoom_step <n>` | the zoom left step 0; `camera_info` carries the pinhole model |
| `camera_info  calibration on, zoom_step 0` | the zoom returned to step 0; `camera_info` carries the calibration |
| `Snapshot  <path>` | a snapshot is written |
| `snapshot refused - <dir> not writable. ...` | `snapshot_dir` is not writable |
| `snapshot refused - <dir> free <n> MB, minimum free space <m> MB. ...` | free space is under `record_min_free_mb` |
| `snapshot refused - <media> used <n> MB, size cap <m> MB. ...` | the media folder containing `snapshot_dir` is at `record_dir_max_mb` |
| `snapshot refused - <dir> free space unreadable. ...` | the free space of `snapshot_dir` is unreadable |
| `snapshot refused - <media> size unreadable. ...` | the media folder containing `snapshot_dir` is unreadable with a cap set |
| `snapshot refused - no decoded frame yet. ...` | the stream has not delivered a frame since its last open |
| `snapshot refused - no decoder, the stream publishes no images. ...` | `publish_raw` and `publish_compressed` false: the node decodes no frame |
| `snapshot refused - <path> exists. ...` | the path the request names already exists |
| `snapshot  JPEG conversion failed, <reason>` | the frame did not encode; no file is written |
| `snapshot  <path> not written. Check <dir>.` | the file write failed |
| `Record host  <location>` | host recording started; `<location>` is the segment pattern |
| `Record host  off` | host recording stopped |
| `record_host refused - custom pipeline set. ...` | a node with `gst_pipeline` does not record |
| `record_host refused - <dir> not writable. ...` | `<dir>` is not writable |
| `record_host refused - <dir> free space unreadable. ...` | the free space of `<dir>` is unreadable |
| `record_host refused - <dir> free <n> MB, minimum free space <m> MB. ...` | free space is under `record_min_free_mb` |
| `record_host refused - <media> size unreadable. ...` | the media folder is unreadable with a cap set |
| `record_host refused - <media> used <n> MB, size cap <m> MB. ...` | the media folder is at `record_dir_max_mb` |
| `Record host  stopped, <dir> free <n> MB, minimum free space <m> MB. ...` | free space fell under `record_min_free_mb` while recording |
| `Record host  stopped, <media> used <n> MB, size cap <m> MB. ...` | the media folder reached `record_dir_max_mb` while recording |
| `Record host  stopped, <media> size unreadable. ...` | the media folder was unreadable at the first size check of a recording with a cap |
| `Record host  <media> size unreadable, used <n> MB from the last scan, size cap <m> MB` | a later rescan failed; the cap counts the last scan until the next rescan, 60 s later |
| `Record host  stopped, <dir> free space unreadable. ...` | the free space of `<dir>` became unreadable while recording |
| `Record host  stopped, no key frame in 10 s. Record again to resume.` | no key frame reached the recorder within 10 s of its first frame; no file is written |
| `Record host  stopped, <reason>. Record again to resume.` | writing a segment failed; the stream restarts without recording and counts no reopen |

SIGINT stops the stream and the node exits with status 0; the camera accepts the next connection at once. Streaming for 60 s clears the reopen count.

## Output encoding

The output encoding sets the decode cost.

| `output_encoding` | Bytes per pixel | Hardware path cost |
|---|---|---|
| `mono8` | 1 | none beyond the decoder |
| `bgra8` | 4 | none beyond the decoder; the fourth byte is padding |
| `bgr8`, `rgb8` | 3 | a CPU colour conversion, about 5 points of a core per 720p30 stream |

## CPU

The table gives node CPU in percent of one core for a 1280x720 H.264 stream at 30 fps.

| Path | With an image subscriber | Without |
|---|---|---|
| hardware `bgr8` | 17 | 12 |
| hardware `bgra8` | 14 | 7 |
| hardware `mono8` | 9 | 7 |
| software `bgr8` | 48 | |
| no image output, `packets` or a sink | 2 | 2 |

## Sink and relay receivers

The receivers below decode a sink the way QGC does. They run on the receiving machine or on the host.

This receiver decodes an H.264 sink on port 5600.

```
GST_PLUGIN_FEATURE_RANK=nvv4l2decoder:NONE gst-launch-1.0 -v udpsrc uri=udp://0.0.0.0:5600 caps="application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264" ! rtpjitterbuffer ! parsebin ! decodebin3 ! fpsdisplaysink video-sink=autovideosink text-overlay=false
```

This receiver decodes an H.265 sink on port 5600.

```
GST_PLUGIN_FEATURE_RANK=nvv4l2decoder:NONE gst-launch-1.0 -v udpsrc uri=udp://0.0.0.0:5600 caps="application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H265" ! rtpjitterbuffer ! parsebin ! decodebin3 ! fpsdisplaysink video-sink=autovideosink text-overlay=false
```

A multicast sink is received with the group in the uri, for example `uri=udp://239.1.1.1:5600`. Without a display, `fakevideosink` replaces `autovideosink`; a rising `rendered` count and no `ERROR` line show a decoded sink.

One sender per port is confirmed by counting the RTP sources on the port for 3 s; a count above 1 means two sinks target it.

```
python3 -I -c "import socket,time;s=socket.socket(2,2);s.bind(('0.0.0.0',5600));s.settimeout(1);e=time.time()+3;x=set();exec('while time.time()<e:\n try:x.add(s.recv(2000)[8:12].hex())\n except OSError:pass');print('ssrcs',len(x))"
```

This receiver decodes one stream of the relay server; each further receiver adds a client and no camera session.

```
GST_PLUGIN_FEATURE_RANK=nvv4l2decoder:NONE gst-launch-1.0 -v rtspsrc location=rtsp://<host-address>:8554/<camera>/visible latency=0 protocols=tcp ! parsebin ! decodebin3 ! fpsdisplaysink video-sink=autovideosink text-overlay=false
```
