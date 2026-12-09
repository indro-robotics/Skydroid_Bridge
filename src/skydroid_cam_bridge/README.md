# skydroid_cam_bridge

The skydroid_cam_bridge package is the camera bridge of the [skydroid_bridge workspace](../../README.md).

- `skydroid_cam_bridge`: the service roles `core`, `ros` and `mavlink`.
- `skydroidctl`: service states, the adapter switches, the setup log and camera commands from a shell.
- `skydroid_webui`: the web UI on port 8781, and on 8782 over https.
- `camera_definition`: writes the QGC camera definition files from the profiles.
- `config/profiles/`: one file per camera model, the defaults every camera file is built from.
- `config/defaults/`: the node file and camera file templates.

| Document | Content |
|---|---|
| [docs/ros_interface.md](docs/ros_interface.md) | every topic, service, action, parameter and setting |
| [docs/mavlink_interface.md](docs/mavlink_interface.md) | every MAVLink message and command, and what QGC and PX4 do with it; with mavlink-router only |
| [docs/video_pipeline.md](docs/video_pipeline.md) | video streams, relay server, forwarding to QGC, recovery, video logs |
| [docs/px4_integration.md](docs/px4_integration.md) | PX4 setup, flight controller parameters, message flow, link check; with mavlink-router only |
| [docs/web_gui.md](docs/web_gui.md) | every tab, control and API route of the web UI |

## Camera models

The bridge supports these Skydroid camera models; the profile is the value of a camera file's `profile` key.

| Model | Profile |
|---|---|
| C01 | `c01` |
| C01 Pro | `c01pro` |
| C10 | `c10` |
| C10 Pro | `c10pro` |
| C11 | `c11` |
| C12, C12 Pro | `c12` |
| C12 AI | `c12ai` |
| C13 | `c13` |
| C14, C14 Lite | `c14` |
| C14 Pro | `c14pro` |
| C20 | `c20` |
| any other model | `generic` |

## ROS settings

The ROS section of the Node tab sets the first two keys below for every camera, and each camera's ROS section on the Configuration tab sets the others.

| Key | Web UI | Default | Values |
|---|---|---|---|
| `ros.domain_id` | ROS domain | `0` | 0 to 101 |
| `ros.local_only` | Local only | `false` | `true` keeps the topics and services on this host |
| `ros.namespace` | Namespace | `/skydroid/<camera>` | ROS namespace of the camera's names |
| `tf.base_frame` | Vehicle body frame | `base_link` | TF frame of the vehicle pose |
| `tf.world_frame` | World frame | `map` | TF frame of the vehicle position and tracked points |
| `tf.max_age_s` | TF stale timeout | `0.3` | s |
| `video.streams.<stream>.raw` | Raw images | `true` | `true` publishes `<stream>/image_raw` |
| `video.streams.<stream>.compressed` | Compressed images | `true` | `true` publishes `<stream>/image_raw/compressed` |
| `video.streams.<stream>.packets` | Foxglove compressed video | `false` | `true` publishes `<stream>/packets` |
| `video.streams.<stream>.max_fps` | Frame rate cap | `0`, every frame | fps |
| `video.reliable` | Image delivery | `false`, Best effort | `true`, Reliable |
| `video.output_encoding` | Image pixel format | `bgr8` | `bgr8`, `rgb8`, `mono8`, `bgra8` |

## ROS network

ROS domain and Local only apply when the ROS adapter restarts. Load them into the shell of a ROS program on the host, and stop the ROS 2 daemon after a change.

```bash
eval "$(skydroidctl ros env)"
ros2 daemon stop
```

A machine other than the host receives the topics with Local only off, the same domain and skydroid_msgs built from this revision.

- Over a radio link, view the relay stream or the compressed images: raw images send every frame across the link.
- Two vehicles on one network need two ROS domains: their topic names and TF frames are the same.

## Vehicle pose

The ROS adapter reads the vehicle pose from TF only. Publish the transform from each camera's World frame to its Vehicle body frame; while the transform is missing or older than TF stale timeout, point tracking pauses and earth-frame yaw and heading follow stop.

## Point tracking

Publish a 3D point on `gimbal/track` to keep the gimbal pointed at it. A point in the World frame stays on target as the vehicle moves; a point in the Vehicle body frame turns with the vehicle. An empty frame or a NaN point clears the track. Publish the point again after a restart of the bridge or of the camera.

```bash
ros2 topic pub --qos-reliability reliable --qos-durability transient_local /skydroid/<camera>/gimbal/track geometry_msgs/msg/PointStamped "{header: {frame_id: map}, point: {x: 20.0, y: 5.0, z: 0.0}}"
```

## Topics and services

Names are relative to the camera's Namespace, and the camera's parameters are named `<camera>.<key>`. Each camera's ROS section on the Configuration tab switches each topic, service and action on or off. Angles are degrees and rates degrees per second, signed as REP 103: roll right side down positive, pitch down positive from the horizon, yaw left positive from the nose.

| Name | Kind | Function |
|---|---|---|
| `gimbal/rate_cmd` | topic in | y pitch rate, z yaw rate |
| `gimbal/angle_cmd` | topic in | y pitch, z yaw, vehicle frame |
| `gimbal/angle` | topic in | angle in the vehicle or earth frame |
| `gimbal/track` | topic in | gimbal pointed at a 3D point in any TF frame |
| `zoom_cmd`, `camera/zoom_rate` | topic in | zoom preset or continuous zoom |
| `gimbal/state` | topic out | gimbal attitude, heading, mode, gimbal condition |
| `camera/status` | topic out | link, model, recording, SD card |
| `camera/zoom` | topic out | zoom step, factor, field of view |
| `<stream>/image_raw` | topic out | decoded video |
| `<stream>/image_raw/compressed` | topic out | JPEG images of the stream |
| `<stream>/packets` | topic out | the camera's encoded video as foxglove_msgs/CompressedVideo |
| `gimbal/set_angle`, `gimbal/hold_heading` | service | pointing with a reply |
| `gimbal/center` | service | gimbal to centre, ends any pointing mode |
| `gimbal/point_down` | service | lens straight down |
| `gimbal/stop` | service | halts motion, ends any pointing mode |
| `capture`, `record` | service | photo, recording on or off on the camera's ticked targets |
| `camera/set_zoom`, `camera/set_setting` | service | zoom target, one camera setting |
| `camera/track/start`, `camera/track/stop` | service | the camera's image tracker |

```bash
ros2 topic pub --once /skydroid/<camera>/gimbal/angle_cmd geometry_msgs/msg/Vector3 "{x: 0.0, y: 45.0, z: -30.0}"
ros2 service call /skydroid/<camera>/record std_srvs/srv/SetBool "{data: true}"
ros2 param set /skydroid_cam_bridge <camera>.settings.palette ironbow
```
