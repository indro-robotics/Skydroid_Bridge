# Video pipeline

This document describes how the bridge runs the camera video streams: one `video_node` process of the skydroid_cam_video package per stream and one relay server, started, supervised and logged by the video manager of the core service, and the video nodes of the ROS adapter that publish the ROS images. The node's own parameters and status are in the [skydroid_cam_video README](../../skydroid_cam_video/README.md).

## Streams

Every stream the camera's profile lists runs in the core from core start, regardless of the ROS and MAVLink switches. The core's video node of each stream pulls it once from the camera and serves the relay server, the web UI preview, the Forward video to targets and System storage. While the ROS adapter runs and the camera's ROS is on, the adapter runs one more video node for each stream with `raw`, `compressed` or `packets` on, which reads the stream from the relay server and publishes those outputs.

A C14LITE runs the visible stream only.

| Profile | Stream | URL | Encoding |
|---|---|---|---|
| c14, generic | visible | `rtsp://<camera-ip>:554/stream=1` | H.264 |
| c12, c12ai, c13 | visible | `rtsp://<camera-ip>:554/stream=1` | H.265 |
| c14pro | visible | `rtsp://<camera-ip>:554/stream=1` | H.265, or `settings.stream.encoding` |
| c14, c14pro | thermal | `rtsp://<camera-ip>:555/stream=2` | H.264 |
| c12, c12ai, c13 | thermal | `rtsp://<camera-ip>:555/stream=2` | H.265 |
| c01, c01pro | visible | `rtsp://<camera-ip>:554/stream=0` | H.265 |
| c10, c10pro, c11 | visible | `rtsp://<camera-ip>:554/stream=0` | H.264 |
| c20 | visible | `rtsp://<camera-ip>:554/main` | H.264 |

## Relay server

The relay server re-serves every camera stream on the host at `rtsp://<host-address>:8554/<camera>/<stream>`, for any number of clients: QGC, VLC, recorders. Stream addresses on the Control tab shows each relay URL with a Copy control, and VIDEO_STREAM_INFORMATION advertises it to QGC while the stream has no Forward video to target.

```bash
gst-launch-1.0 rtspsrc location=rtsp://<host-address>:8554/front/visible latency=0 ! fakesink
```

The video node sends each stream as RTP to a loopback port for the relay server and the web UI preview. The ports start at 25600: ten per camera with streams in camera name order, one per stream in profile order, so the first camera's visible and thermal streams use 25600 and 25601. Keep these ports and port 8554 free on the host.

A stream whose video node does not run previews from the camera's own RTSP URL and follows a new camera address within about 3 s of the change.

## Topics and services

Topics and services of a stream are under its stream base, `/skydroid/<camera>/<stream>/` unless the camera's `ros.namespace` or `ros.names` sets another, while the camera's ROS is on. `ros.names` also renames each name of the table as `<stream>/<name>`: a name not renamed follows the stream base, `image_raw/compressed` follows `image_raw`, and `camera_info` sits beside `image_raw`. `<stream>/alive`, `<stream>/video/status` and `<stream>/camera_info` in the camera's `ros.off` are not created.

| Name | Kind | Type | Content |
|---|---|---|---|
| `image_raw` | topic | sensor_msgs/Image | decoded frames in the stream's optical frame, while the stream's `raw` is true |
| `image_raw/compressed` | topic | sensor_msgs/CompressedImage | JPEG of the frames, while the stream's `compressed` is true and a subscriber exists |
| `camera_info` | topic | sensor_msgs/CameraInfo | calibration at zoom step 0; else uncalibrated with zero distortion, a pinhole model from the profile field of view scaled by the zoom factor |
| `packets` | topic | foxglove_msgs/CompressedVideo | the camera's encoded video, `h264` or `h265`, not decoded, while the stream's `packets` is true |
| `alive` | topic | std_msgs/Bool | latched; true within 0.5 s of the first frame, false when the stream stops or no frame arrives for 5 s |
| `video/status` | service | std_srvs/Trigger | `running, pid <n>`, or `stopped` with success false |

`image_raw`, `image_raw/compressed` and `camera_info` publish at up to the stream's `max_fps`; `packets` carries every access unit. With `camera/zoom` in the camera's `ros.off`, the pinhole model of `camera_info` follows the camera's zoom factor and a calibrated stream its zoom step, both read from the camera state. The node service `/skydroid_cam_bridge/video/status_all` (std_srvs/Trigger) reports every stream. No service starts or stops a stream.

Foxglove reads `packets`; every ROS image tool reads `image_raw/compressed`.

```bash
ros2 service call /skydroid/front/visible/video/status std_srvs/srv/Trigger
ros2 topic echo /skydroid/front/visible/alive
```

## Camera file keys

The `video` block of a camera is read at the camera's start; a change of `video.reliable`, `video.output_encoding` or a stream's `raw`, `compressed`, `packets`, `max_fps`, `optical_frame` or `calibration` rebuilds the camera's ROS images and leaves the camera link running. The label in parentheses is the web UI's.

| Key | Default | Function |
|---|---|---|
| `video.streams` | [] | map of stream name to the stream keys below; every profile stream runs either way |
| `video.reliable` | false | RELIABLE images and camera_info, else BEST_EFFORT (Image delivery) |
| `video.output_encoding` | bgr8 | `bgr8`, `rgb8`, `bgra8` or `mono8` (Image pixel format) |
| `video.rtsp_transport` | tcp | `tcp`, `udp` or `auto`: how the video node pulls the camera stream (Camera video link) |
| `video.latency_ms` | 0 | delay added to absorb network jitter, ms (Video jitter buffer) |

Each stream entry `video.streams.<stream>` takes its own keys.

| Key | Default | Function |
|---|---|---|
| `raw` | true | publishes `image_raw` and `camera_info` while ROS is on (Raw images) |
| `compressed` | true | publishes `image_raw/compressed` and `camera_info` while ROS is on (Compressed images) |
| `packets` | false | publishes the encoded video on `packets` while ROS is on (Foxglove compressed video) |
| `max_fps` | 0 | highest frame rate of the raw and compressed images, fps; 0 publishes every frame (Frame rate cap) |
| `optical_frame` | '' | frame of the stream's images and optical TF frame; `<camera>_<stream>_optical` by default (Visible optical frame, Thermal optical frame) |
| `sinks` | [] | each `udp://<host>:<port>`: the stream as RTP over UDP (Forward video to) |
| `forward` | true | sends the stream to its `sinks`; false stops forwarding and keeps the targets (Forward video) |
| `calibration` | '' | ROS camera_info YAML in `calibrations/` of the settings folder, else in the package (Calibration) |

The Frame rate cap field shows the frame rate of the decoded stream beside it, as `up to 25 fps`; without a decoded stream the note is absent.

## Encoding and decoding

The camera encodes the video of each lens and serves it over RTSP; the bridge never re-encodes the camera video.

| Output | Path through the node | Keys |
|---|---|---|
| `image_raw` | RTSP, then the Jetson hardware decoder, then the pixel format | `raw`, `video.output_encoding`, `max_fps` |
| `image_raw/compressed` | decoded frames as JPEG | `compressed`, `max_fps` |
| `packets` | the camera's H.264 or H.265 access units, not decoded | `packets` |
| Forward video to | the camera's stream as RTP to each target, not decoded | `sinks` |
| relay server and preview | the camera's stream as RTP to the loopback port, not decoded | none |

The node decodes only while `raw` or `compressed` is on and the ROS branch of the camera runs; a stream that only forwards and relays uses almost no CPU. Decoding runs on the hardware decoder and falls back to software when the hardware decoder fails to open.

The camera's own encoder is set by the camera settings below, written over the control link from the Video section of the camera view on each model whose profile lists them.

| Setting | Function |
|---|---|
| `settings.video.bitrate_kbps` | bitrate, 1024, 2048, 4096 or 8192 kbit/s |
| `settings.video.flip_h`, `settings.video.flip_v` | horizontal and vertical flip |
| `settings.stream.encoding` | H.264 or H.265 on a c14pro, C12PRO or C14LITE; the node follows it at the next stream start |

On a model with mount modes the web UI offers no flip switch: each mount change sets both flips, on for Inverted and off for Standard.

A calibration file is a ROS camera_info YAML as `camera_calibration` writes it, made at the stream's own image size, for the main stream of a model without electronic image stabilisation. The Configuration tab stores a dropped file, or a calibration solved from captured frames, as `calibrations/<camera>_<stream>.yaml` in the settings folder and names it in the stream's `calibration` key; the stream reads it at its next start and publishes it at zoom step 0 only.

## Forward video to QGC

A Forward video to target, one `udp://<host>:<port>` entry of `sinks`, receives the camera stream unchanged as RTP (payload type 96, parameter sets with every key frame), for a receiver that takes video only on a UDP port. QGC receives it on its UDP video port (5600 by default), and VIDEO_STREAM_INFORMATION advertises the port of the first target, so QGC configures its receiver from the bridge. A change of `sinks` restarts the stream.

> Each target needs its own host and port: two streams to one port corrupt both.

QGC 5.0 or later configures its receiver for an H.265 stream (c01, c01pro, c12, c12ai, c13, c14pro). QGC 4.4 always opens an H.264 receiver; set its Video Source to UDP h.265 Video Stream by hand and turn off its automatic stream configuration.

## Recovery

A stream that delivers no data for 5 s is reopened in place by the node once. After that the node exits and its manager restarts it after 1.5, 1.5, 1.5, 1.5, 1.5, 3, 8, then 30 s between attempts, for as long as the core or the ROS adapter runs.

On stop the manager sends SIGINT, the node ends the RTSP session with the camera, and the manager sends SIGKILL after a grace period. Shutdown of the core stops every stream before the core exits.

> The hardware decoder rejects 4:4:4 H.265. The stream continues on the software decoder.

## Logs

Each start of a stream writes one log file under `run_logs/video/<camera>_<stream>/` in the workspace, or under `run_logs/video_ros/<camera>_<stream>/` for a video node of the ROS adapter; the 20 most recent are kept. The table lists the failure lines of the node log, their meaning and the action.

| Line | Meaning | Action |
|---|---|---|
| `Pipeline  unparsable, <reason>` | a GStreamer element is missing | check the GStreamer plugins on the host |
| `Pipeline  start failed` | the stream did not open | check the camera address and the stream URL |
| `gst_pipeline  no appsink` | a custom pipeline lacks the sink | end the pipeline with `appsink` |
| `appsink caps  <caps>, expected raw video` | the decoder output format is unknown | change Image pixel format |
| `Pipeline  stalled, no sample for <n> s, deadline <n> s` | the stream stopped delivering | none; the node reopens it |
| `internal_retries  <n> exhausted, exiting` | in-place reopens failed | none; the manager restarts the stream |
| `image_raw  encoding empty, gst format <format> has no ROS encoding` | the frame format has no ROS encoding | change Image pixel format |
