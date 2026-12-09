# skydroid_bridge

The skydroid_bridge workspace connects Skydroid gimbal cameras to ROS 2 and, over MAVLink, to a PX4 flight controller, with a web UI that operates and configures the cameras.

- [skydroid_cam_bridge](src/skydroid_cam_bridge/README.md): the core, the ROS and MAVLink adapters, the web UI and `skydroidctl`.
- [skydroid_cam_video](src/skydroid_cam_video/README.md): the video pull, image outputs and relay server of each stream.
- [skydroid_msgs](src/skydroid_msgs/README.md): the messages, services and actions of the ROS adapter.
- [docs/install.md](docs/install.md): the installer's checks and summary, reboot and resume, and the uninstall.

## Requirements

The bridge requires these components, none of which the installer installs.

| Component | Requirement | Needed for |
|---|---|---|
| JetPack | 6 (L4T R36, Ubuntu 22.04) on an Orin module | the host |
| ROS 2 | Humble, `ros-humble-ros-base` from packages.ros.org: [install guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) | every service |
| git-lfs | installed before cloning the workspace | the stored camera firmware images |
| Skydroid camera | a model of [Camera models](src/skydroid_cam_bridge/README.md#camera-models) | the camera links |
| mavlink-router | v4 or later | the MAVLink adapter only |
| PX4 | 1.13 or later | the MAVLink adapter only |
| QGC | 4.4 or later; 5.0 or later for H.265 streams without manual setup | camera and gimbal controls over MAVLink |

## Install, update and uninstall

The installer and the uninstaller run in the workspace folder as the user the services run as, without sudo; the installer asks for the sudo password once, at the start of the run, when sudo needs one.

| Command | Effect |
|---|---|
| `./install.sh` | installs or updates; on a terminal, prompts for attached or detached |
| `tmux attach -t skydroid-setup` | returns to a detached setup |
| `./install.sh --dry-run` | prints every change; changes nothing |
| `./uninstall.sh` | removes the install; keeps the media folder, the settings and the setup logs |

On a host without mavlink-router, the install leaves out the [MAVLink adapter](docs/install.md#mavlink-adapter) and the web UI shows no MAVLink control; install mavlink-router, then run `./install.sh` again. An update leaves each camera file unchanged; Reset to defaults on the Configuration tab gives a camera its model's new defaults.

## Usage

The web UI and `skydroidctl` operate the bridge, and the stream addresses carry the video of each camera.

### Web UI

The web UI is served at `http://<host-address>:8781/` to any machine on a network of the host. To choose the folder of Download to this computer on the Media tab in a Chromium browser, open `https://<host-address>:8782/` and accept its self-signed certificate.

| Tab | Function |
|---|---|
| Control | each camera: preview, gimbal, zoom, capture, image settings |
| Media | pictures and videos in System storage and on each camera's card |
| Configuration | add, find and remove cameras, [second camera on a factory address](src/skydroid_cam_bridge/docs/web_gui.md#second-camera-on-a-factory-address); each camera's settings; firmware |
| Node | the adapter switches and the bridge-wide settings |
| About | this guide |

### Stream addresses

Each camera stream is available at these addresses, where `<stream>` is `visible`, or `thermal` on a model with a thermal lens.

| Output | Address |
|---|---|
| RTSP relay, for QGC, VLC and recorders | `rtsp://<host-address>:8554/<camera>/<stream>` |
| RTP forwarding | each `udp://<host>:<port>` target of the camera's Forward video to |

### skydroidctl

The `skydroidctl` command runs on the host as the user the services run as; `<camera>` is a camera name, and `skydroidctl <command> --help` describes each command.

| Command | Effect |
|---|---|
| `skydroidctl status` | state of every service, the reason and fix of a failed one, then the camera table |
| `skydroidctl watch` | the camera table, updated until Ctrl-C |
| `skydroidctl discover` | the cameras answering on the searched subnets |
| `skydroidctl ros on`, `off`, `restart` | switches the ROS adapter |
| `skydroidctl ros env` | the `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY` lines of the ROS adapter |
| `skydroidctl config show`, `validate` | prints the settings files; lists their errors |
| `skydroidctl config reload` | reads the settings files again and restarts each camera whose file changed |
| `skydroidctl config set [--camera <camera>] <key> <value>` | writes one key of the node file, or of that camera's file |
| `skydroidctl logs setup` | the latest setup log |
| `skydroidctl angle <camera> <yaw> <pitch>` | gimbal to an angle, deg, right and up positive |
| `skydroidctl rate <camera> <yaw> <pitch> [<seconds>]` | gimbal rate, deg/s, right and up positive, for 1 s by default |
| `skydroidctl zoom <camera> <level>` | `original`, `0x` to `4x`, `in`, `out`, `tele` or `wide` |
| `skydroidctl center [<camera>]`, `down`, `stop` | gimbal to centre, lens down, gimbal stop |
| `skydroidctl capture [<camera>]` | one photo on the ticked targets |
| `skydroidctl record [<camera>] on`, `off` | recording on or off on the ticked targets |
| `skydroidctl settings <camera> [<key> <value>]` | the camera settings table, or one setting written |

### Camera network

The install adds two camera network profiles on the wired Ethernet port, and neither starts at boot. `Skydroid-G30` takes an address from the G30 controller and reaches the camera subnet through it; `Skydroid-direct` has a fixed address in the camera subnet for a camera cabled to the host. Start one with `up` and stop it with `down`.

```bash
sudo /usr/local/lib/skydroid_bridge/skydroid_network up g30
sudo /usr/local/lib/skydroid_bridge/skydroid_network up direct
```

## Parameters

The node file `~/.config/skydroid_bridge/node.yaml` contains the bridge-wide settings and each camera file `~/.config/skydroid_bridge/cameras/<camera-ip>_<port>.yaml` the settings of one camera, in the home folder of the user the services run as. The web UI writes them, and `skydroidctl config set` writes one key from a shell. The other ROS keys are listed in [ROS settings](src/skydroid_cam_bridge/README.md#ros-settings).

### Node file

The Camera search card of the Configuration tab sets the `discovery` keys of the node file, and the Node tab sets the others.

| Key | Web UI | Default | Values |
|---|---|---|---|
| `ros.enabled` | ROS service | `false` | `true` runs the ROS adapter |
| `recording.folder` | Media folder | `~/skydroid_media` | absolute path, or one starting with `~` |
| `recording.max_mb` | Folder size cap | `0`, no cap | MB |
| `recording.segment_s` | Video file length | `0`, no split | 0 to 3600 s |
| `recording.format` | Video file type | `mp4` | `mp4`, `mkv` |
| `recording.min_free_mb` | Minimum free space | `500` | MB |
| `web.port` | Web UI port | `8781` | TCP port |
| `web.bind` | Web UI address | `0.0.0.0`, every network | an address of the host |
| `discovery.enabled` | Search at start | `true` | `true` adds the cameras found, at start and every 30 s |
| `discovery.subnets` | Subnets searched | `[192.168.144.0/24]` | list of subnets |

### Camera file

The capture boxes of the Control tab set `recording.card` and `recording.host`, and the camera's sections on the Configuration tab set the other camera file keys.

| Key | Web UI | Default | Values |
|---|---|---|---|
| `name` | Name | set at Add camera | a letter, then letters, digits and underscores |
| `profile` | Camera model | set at Add camera | a profile of [Camera models](src/skydroid_cam_bridge/README.md#camera-models) |
| `ip` | IP address | `192.168.144.108` | camera address |
| `gimbal.mount` | Mount | `hoisted`; `nose` on the C01 | `hoisted` (Standard), `inverted`, `nose`, as the model offers |
| `ai.install_angle_deg` | Install angle | 30 on the C01, 45 on the C01 Pro | 20 to 60 deg |
| `ros.enabled` | ROS topics and services | `true` | `false` keeps the camera off ROS |
| `video.streams.<stream>.forward` | Forward video | `true` | `false` stops forwarding and keeps the targets |
| `video.streams.<stream>.sinks` | Forward video to | `[]` | `udp://<host>:<port>` each, such as QGC on port 5600 |
| `video.rtsp_transport` | Camera video link | `tcp` | `tcp`, `udp`, `auto` |
| `recording.card` | Camera SD card | `true` | photo and recording target |
| `recording.host` | System storage | `false` | photo and recording target |

## Services

The bridge runs as these systemd units.

| Unit | Runs | Function |
|---|---|---|
| `skydroid_bridge.service` | always | the core: camera links, video relay, media, firmware |
| `skydroid_ros.service` | while ROS service is on | the ROS adapter: topics, services, TF frames and images of every camera |
| `skydroid_webui.socket` | always | ports 8781 and 8782 of the web UI |
| `skydroid_webui.service` | from the first connection | the web UI |
| `skydroid-setup-resume.service` | after a reboot during a setup | resumes the setup where sudo needs no password |

## MAVLink

The MAVLink adapter, `skydroid_mavlink.service`, presents the camera linked on the Node tab to the flight controller and QGC as a MAVLink camera and gimbal. This section applies on a host with mavlink-router installed. Set the flight controller parameters the [PX4 setup](src/skydroid_cam_bridge/docs/px4_integration.md#setup) lists.

| Command | Effect |
|---|---|
| `skydroidctl mavlink on`, `off`, `restart` | switches the MAVLink adapter |
| `skydroidctl armed` | armed, disarmed or unknown, from the flight controller |
| `skydroidctl router-endpoints` | the router endpoint block of each camera with MAVLink on |

While the flight controller reports the vehicle armed, switching an adapter off or restarting it is refused.

### MAVLink router

The MAVLink section of the Node tab links one camera and keeps its endpoint in the router file.

| Key | Web UI | Default | Values |
|---|---|---|---|
| `mavlink.enabled`, node file | MAVLink service | `false` | `true` runs the MAVLink adapter |
| `mavlink.enabled`, camera file | Camera | `false` | `true` on the one camera linked to MAVLink |
| `mavlink.endpoint.port` | Listening port | `14580` | 1024 to 65535, one per camera |
| `mavlink.camera_component_id` | Camera component id | `100` | 100 to 105 |
| `mavlink.gimbal_component_id` | Gimbal component id | `154` | 154, 171 to 175 |
| `mavlink.camera_definition.http_port` | Camera definition port | `8780` | TCP port |
| `mavlink.camera_definition.host` | Camera definition address | the first address of the host | address QGC fetches the definition from |
| `mavlink.router_manage` | Manage router file | `true` | `false` leaves the router file to hand edits |
| `mavlink.router_conf` | Router file | the running router's file | a `.conf` file in a MAVLink router folder |

With Manage router file on, linking, unlinking or removing the camera, a change of its address, model or Listening port, Save and restart router and Restore router file each restart the router, and the ground station link drops for about 2 s; [web_gui.md](src/skydroid_cam_bridge/docs/web_gui.md#node-tab) describes the router file controls.

| QGC shows no camera | Fix |
|---|---|
| MAVLink service and Camera greyed out | start mavlink-router |
| the MAVLink adapter logs `<camera>.mavlink  off - no MAVLink router block` | check Manage router file and Router file on the Node tab |
| Manage router file off, no block of the camera in the router file | add the block `skydroidctl router-endpoints` prints to the router file, then restart mavlink-router |

## Logs

The services write their logs under `run_logs/` in the workspace folder, where `<service>` is `skydroid_bridge`, `skydroid_ros` or `skydroid_mavlink`.

| Path under the workspace | Content |
|---|---|
| `run_logs/services/<service>/<service>.log` | the current start of the service |
| `run_logs/services/<service>/<service>.prev.log`, `prior/` | the start before; earlier starts |
| `run_logs/video/<camera>_<stream>/` | each video stream of the core |
| `run_logs/video_ros/<camera>_<stream>/` | each video stream of the ROS adapter |
| `run_logs/video/rtsp_relay/` | the relay server |
| `run_logs/setup/` | install, update and uninstall runs |

Every unit also logs to the journal, and the web UI logs to the journal only.

```bash
journalctl -u <unit> -f
```
