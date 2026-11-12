# skydroid_cam_bridge

The skydroid_cam_bridge package connects Skydroid gimbal cameras to ROS 2 and to the flight controller over MAVLink. The core service controls every configured camera, runs the gimbal pointing loops, pulls each video stream once and re-serves it. Two adapters, each a service of its own, provide the branches: the ROS adapter gives every camera a ROS branch and the MAVLink adapter gives one camera a MAVLink branch. The MAVLink branch presents the camera as a MAVLink camera and gimbal device to the flight controller, QGC and missions. The ROS branch offers topics, services and TF frames, reads the vehicle attitude and position from TF only, and keeps the gimbal pointed at any 3D point of a TF frame with `gimbal/track`.

- `skydroid_cam_bridge`: the service roles `core`, `ros` and `mavlink`; the core always runs, the ROS and MAVLink adapters switch on and off.
- `skydroidctl`: service states, the adapter switches, the setup log and camera commands from a shell.
- `skydroid_webui`: the web page on port 8781, and on 8782 over https.
- `camera_definition`: writes the QGC camera definition files from the profiles.
- `config/profiles/`: one file per camera model, the read-only defaults every camera file is built from.
- `config/defaults/`: the node file and camera file templates.

The supported camera models and the MAVLink, PX4 and QGC versions are listed under [Compatibility](../../README.md#compatibility) in the workspace README.

The [workspace README](../../README.md) covers the services and the logs; [docs/install.md](../../docs/install.md) covers install, update and uninstall.

| Document | Content |
|---|---|
| [docs/ros_interface.md](docs/ros_interface.md) | every topic, service, action, parameter and setting |
| [docs/mavlink_interface.md](docs/mavlink_interface.md) | every MAVLink message and command, and what QGC and PX4 do with it |
| [docs/video_pipeline.md](docs/video_pipeline.md) | video streams, relay server, forwarding to QGC, recovery, video logs |
| [docs/px4_integration.md](docs/px4_integration.md) | FMU parameters, message flow, link check |
| [docs/web_gui.md](docs/web_gui.md) | the web page on ports 8781 and 8782 |

## Running

The installed services run the package at boot: `skydroid_bridge.service` (the core) always, `skydroid_ros.service` and `skydroid_mavlink.service` while switched on. The switches are ROS service and MAVLink service in the ROS and MAVLink sections of the Node tab, and `skydroidctl`. Switching an adapter off or restarting it is refused while the vehicle is armed.

```bash
skydroidctl status
skydroidctl ros on
skydroidctl mavlink off
```

Without the services, the launch file starts one ROS node that runs its own cameras, from the service user's settings folder or from the one `config_dir` names. A settings folder in use by the core service or another node is refused: pass another `config_dir`.

```bash
ros2 launch skydroid_cam_bridge bridge.launch.py config_dir:=<config-dir>
```

## Enable switches

The ROS service and MAVLink service switches start or stop a branch for every camera; each camera's `ros.enabled` and `mavlink.enabled` keep one camera off a branch, as tabulated in the [workspace README](../../README.md#camera-settings). The camera link, the video streams, System storage and the web page run with both adapters off. A camera with both branches off logs one line naming the switches that are off.

## ROS network

The ROS section of the Node tab sets the ROS domain of the bridge topics, 0 to 101 (0 by default), and Local only, off by default; both apply when ROS restarts. A ROS program on the host receives the topics only with the same domain and the same Local only setting, and `skydroidctl ros env` prints the lines for its shell.

```bash
export ROS_DOMAIN_ID=<domain>
export ROS_LOCALHOST_ONLY=<local-only>
ros2 daemon stop
ros2 topic list
```

`<local-only>` is 1 with Local only on and 0 with it off; with a mismatch in either direction the program receives nothing. The ROS 2 daemon keeps the setting it started with: run `ros2 daemon stop` after a change.

A program on another machine receives the topics with Local only off, the same domain, skydroid_msgs built on that machine from this revision, UDP multicast passing between the machines, and the firewall open for UDP 7400 plus 250 times the domain and the ports above it. With Local only off:

- discovery goes out on every interface of the host, the radio link included;
- a remote subscriber to raw images pulls every frame across its link; over a radio link the relay or the compressed images are the remote view;
- any machine on the network and domain can call every bridge service;
- two vehicles on one network need two ROS domains, since their topic names and TF frames are the same.

## Point tracking

Point tracking keeps the gimbal pointed at a 3D point in any TF frame while the vehicle moves. A point in a world frame such as `odom` stays on target as the vehicle moves, and a point in the body frame turns with the vehicle. Publish the point on `gimbal/track`; a point published before a restart of the bridge or of the camera does not resume its track, and an empty frame or a NaN point clears it. [docs/ros_interface.md](docs/ros_interface.md#point-tracking) gives the QoS and the hold rules.

```bash
ros2 topic pub --qos-reliability reliable --qos-durability transient_local /skydroid/front/gimbal/track geometry_msgs/msg/PointStamped "{header: {frame_id: odom}, point: {x: 20.0, y: 5.0, z: 0.0}}"
```

## Main topics and services

The topic and service names below are relative to the camera's namespace, `/skydroid/<camera>` by default, and the camera's parameter names start with its parameter prefix, the camera name by default; the ROS section of the configuration page sets both and switches each topic, service and action on or off. Angles are degrees and rates degrees per second, signed as REP 103: roll right side down positive, pitch down positive from the horizon, yaw left positive from the nose. Gimbal commands go to the camera as given whether the vehicle is armed or not, the latest command from ROS, MAVLink or the web UI applies, and the camera's own angle limits, speeds and accelerations apply.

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
| `<stream>/packets` | topic out | the camera's encoded video as foxglove_msgs/CompressedVideo, off by default |
| `gimbal/set_angle`, `gimbal/hold_heading` | service | pointing with a reply |
| `gimbal/center` | service | gimbal to centre, ends any pointing mode |
| `gimbal/point_down` | service | lens straight down; refused on the inverted mount |
| `gimbal/stop` | service | halts motion, ends any pointing mode |
| `capture`, `record` | service | photo, recording on or off on the camera's ticked capture targets |
| `camera/set_zoom`, `camera/set_setting` | service | zoom target, one camera setting |
| `camera/track/start`, `camera/track/stop` | service | the camera's image tracker |

```bash
ros2 topic pub --once /skydroid/front/gimbal/angle_cmd geometry_msgs/msg/Vector3 "{x: 0.0, y: 45.0, z: -30.0}"
ros2 service call /skydroid/front/record std_srvs/srv/SetBool "{data: true}"
ros2 param set /skydroid_cam_bridge front.settings.palette ironbow
```

## Recording

Every record command (the web Record control, the `record` service, MAVLink video capture) starts and stops each target ticked in the camera's capture boxes: Camera SD card records on the camera's microSD, System storage records the streams of the camera's stream choice into the camera's `videos` folder of the media folder. The capture boxes and the stream choice are on the camera view; the Media section of the Node tab sets the media folder, its size cap, the video file length and the video file type for every camera. A refusal on one target leaves the other recording, and the reply and the Record readout name each target, its refusal and the folder use against the size cap.

| Line | Way out |
|---|---|
| `card refused - no card` | insert a card or record to System storage |
| `System storage recording refused - <folder> used <n> MB, size cap <m> MB` | delete files on the Media page |
| `System storage recording stopped - <folder> used <n> MB, size cap <m> MB` | delete files on the Media page |

## Profiles

A profile fixes the control link, the gimbal axes, the commands the model accepts and its settings.

| Profile | Control link | Axes |
|---|---|---|
| `c01` | UDP 5000 | pitch |
| `c01pro` | UDP 5000 | pitch |
| `c10` | UDP 5000; UDP 9002 or TCP 5000 by choice | yaw, pitch |
| `c10pro` | UDP 5000 | yaw, pitch |
| `c11` | UDP 5000 | yaw, pitch |
| `c12` | UDP 5000 | yaw, pitch |
| `c12ai` | UDP 5000 | yaw, pitch |
| `c13` | UDP 5000 | yaw, pitch |
| `c14` | UDP 5000 | yaw, pitch |
| `c14pro` | UDP 5000 | yaw, pitch |
| `c20` | gimbal TCP 5000, camera TCP 8100 | yaw, pitch |
| `generic` | UDP 5000 | yaw, pitch |

The `generic` profile serves any other model. A pitch-only camera applies the pitch of a gimbal command and refuses a nonzero yaw with one throttled line. The C01 Pro accepts pitch rates and its up, centre and down commands only, and refuses an angle with `pitch rate only`.

## Logs

The service and video logs are listed in the [workspace README](../../README.md#logs), and the media folder in its [Media](../../README.md#media) section. A process started from a terminal logs to that terminal.
