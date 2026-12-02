# skydroid_bridge

The skydroid_bridge workspace connects Skydroid gimbal cameras to ROS 2 on any platform and, over MAVLink, to a PX4 autopilot, with a web UI on port 8781 that operates and configures the cameras. The core service maintains every configured camera link, pulls each video stream once and serves it again at `rtsp://<host-address>:8554/<camera>/<stream>` for QGroundControl (QGC), VLC and recorders. The ROS adapter provides a ROS branch for every camera and the MAVLink adapter a MAVLink branch for one camera, each switched on and off from the web UI or `skydroidctl`.

- [skydroid_cam_bridge](src/skydroid_cam_bridge/README.md): the core, the ROS and MAVLink adapters, the pointing loops, the web UI and `skydroidctl`.
- [skydroid_cam_video](src/skydroid_cam_video/README.md): the video pull, image outputs and relay server of each camera stream.
- [skydroid_msgs](src/skydroid_msgs/README.md): the messages, services and actions of the ROS branch, available in every ROS shell on the host.
- [docs/install.md](docs/install.md): install, update, uninstall and the setup logs.

## Compatibility

The MAVLink branch uses MAVLink 2, common dialect, as a camera of the camera protocol v2 and a gimbal device of the gimbal protocol v2. It requires PX4 1.13 or later as the gimbal manager and camera trigger, QGC 4.4 or later for the camera controls (QGC 5.0 or later configures the H.265 streams without manual setup) and mavlink-router v4 or later for the link. [mavlink_interface.md](src/skydroid_cam_bridge/docs/mavlink_interface.md) lists every message the branch sends and handles.

The camera profiles follow the vendor TOP protocol V1.1.8 and V1.2.0 and the AI protocol V1.1.9. Image tracking and target detection run on the camera only, on the models that have them.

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

## Services

These units start at boot; the adapters run while switched on.

| Unit | Function |
|---|---|
| `skydroid_bridge.service` | the core: camera links, video and relay, media, firmware, camera files; always on |
| `skydroid_ros.service` | the ROS adapter: the ROS branch of every camera |
| `skydroid_mavlink.service` | the MAVLink adapter: the MAVLink branch of the camera selected on the Node tab |
| `skydroid_webui.socket`, `skydroid_webui.service` | the web UI, started on the first connection to port 8781 or 8782 |
| `skydroid-setup-resume.service` | resumes a setup interrupted by a reboot or a power loss |

The adapters and the web UI reach the cameras only through the core. An adapter started before the core waits for it, and a core restart restarts the adapters that are on. A camera link, its video and its media continue with both adapters off.

| Branch | Provides |
|---|---|
| ROS | per camera under its namespace, `/skydroid/<camera>` by default: topics, services, TF frames and images ([ros_interface.md](src/skydroid_cam_bridge/docs/ros_interface.md)) |
| MAVLink | the camera selected on the Node tab, as a MAVLink camera and gimbal device driven by PX4, QGC and missions ([mavlink_interface.md](src/skydroid_cam_bridge/docs/mavlink_interface.md)) |

A failing service restarts after 3 s; the delay doubles up to 60 s. A service stopped by a broken build or a refused setting remains failed, and `skydroidctl status` prints the reason and its FIX line.

## Web UI

The web UI is reachable at `http://<host-address>:8781/` from any machine on the host network ([web_gui.md](src/skydroid_cam_bridge/docs/web_gui.md)). The same page is served at `https://<host-address>:8782/` with a self-signed certificate, which the folder picker of Download to this computer on the Media page requires; the browser warns once per machine.

| Tab | Function |
|---|---|
| Control | operates each camera: preview, gimbal, zoom, capture, image settings |
| Media | pictures and videos of System storage and of each camera's card |
| Configuration | the cameras, each camera's connection, mount and ROS settings, firmware |
| Node | the ROS and MAVLink switches, ROS domain and Local only, the MAVLink camera, media folder, web page address, MAVLink router |
| About | this README and the package README with contents, the version and the maintainer |

## skydroidctl

`skydroidctl` runs the same functions from a shell on the host, as the user the services run as.

| Command | Effect |
|---|---|
| `skydroidctl status` | the state of the core, both adapters and the web UI, then the camera table |
| `skydroidctl ros on`, `off`, `restart` | switches the ROS adapter |
| `skydroidctl mavlink on`, `off`, `restart` | switches the MAVLink adapter |
| `skydroidctl ros env` | the `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY` lines of the ROS adapter |
| `skydroidctl armed` | armed, disarmed or unknown |
| `skydroidctl logs setup` | the latest setup log |
| `skydroidctl config validate`, `reload` | checks the node and camera files; reads them again and restarts each camera whose file changed |
| `skydroidctl config set [--camera <camera>] <key> <value>` | writes one key of the node file, or of that camera's file, with the checks of the web UI |
| `skydroidctl discover` | the cameras answering on the searched subnets |
| `skydroidctl watch` | the camera table at 2 Hz until Ctrl-C |
| `skydroidctl <command> <camera>` | camera commands: `settings`, `ptz`, `rate`, `angle`, `zoom`, `capture`, `record`, `center`, `down`, `stop`, `reboot`, `network-reset` |

Switching an adapter off or restarting it is refused while the vehicle is armed; switching it on is not. `skydroidctl <command> --help` describes each command. Exit codes: 0 done, 1 refused or failed, 2 usage error or core unreachable.

A ROS program on the host reaches the bridge topics only with the adapter's domain and Local only setting.

```bash
eval "$(skydroidctl ros env)"
```

## Camera settings

The settings are stored under `~/.config/skydroid_bridge` of the user the services run as. The node file `node.yaml` contains the bridge-wide settings: the web UI, the media folder, the ROS domain and the adapter switches. Each camera has its own file under `cameras/`, named after its address and port, such as `192.168.144.108_5000.yaml`.

Adding or finding a camera creates its file from the model defaults, and every change made in the web UI, ROS or MAVLink is written to it. Selecting another Camera model rebuilds the file from that model's defaults and Reset to defaults from the same model; both keep the name, the address and, where the model offers it, the mount. When an update changes a model's defaults, the camera file is unchanged until Reset to defaults.

An address change renames the file. Cameras of one model share a factory address: Add camera on the Configuration tab assigns the next free address to a second camera while the other cameras on that address are powered off. After an edit by hand, reload the files.

```bash
skydroidctl config reload
```

`skydroidctl config set` writes one key of the node file, or with `--camera` one key of a camera file, named by the camera's name, `<ip>` or `<ip>:<port>`. The value is read as YAML, and `null` writes the default. A written key prints `<key>  <value>`, followed by a `FIX:` line where it applies at an adapter or core restart or at a reload of the camera files.

```bash
skydroidctl config set discovery.subnets '[192.168.144.0/24]'
skydroidctl config set --camera <camera> mavlink.enabled true
```

The node keys `ros.enabled` and `mavlink.enabled` apply at the first install; on an installed bridge, `skydroidctl ros on` and `skydroidctl mavlink on` switch the adapters.

After an edit by hand, node file keys apply when the core restarts.

```bash
sudo systemctl restart skydroid_bridge
```

Each camera's ROS branch switches on and off on its own under the ROS adapter switch; the MAVLink branch serves the one camera selected on the Node tab.

| Key | Default | Effect when false |
|---|---|---|
| `ros.enabled` of a camera file | true | no topics, services, parameters, TF frames or images for that camera |
| `mavlink.enabled` of a camera file | false | not the camera on the MAVLink branch; true on one camera at a time, selected on the Node tab |
| `discovery.enabled` of the node file | true | only the configured cameras are started |

## Media

Pictures and videos are written to the media folder, `~/skydroid_media` by default, in one folder per camera named after the camera, each with `pictures` and `videos`. A capture from the Control tab saves every stream on screen. The Media folder setting on the Node tab changes the folder for later captures.

## Camera network

The install creates two camera network profiles; neither starts at boot or takes the default route, and the boot default profile is unchanged.

| Profile | Use |
|---|---|
| `Skydroid-G30` | the G30 controller's network over Ethernet, with a route to the camera subnet |
| `Skydroid-direct` | a camera connected directly to the host, at a fixed camera-subnet address |

## MAVLink router endpoints

The MAVLink camera reaches the autopilot and the ground station through the running mavlink-router. Linking or unlinking the MAVLink camera, an address or model change and a delete rewrite its endpoint in the router file (`main.conf`) and restart the router; the ground station link drops for about 2 s, and the other lines of the file are unchanged. The MAVLink switch and the camera selection of the Node tab are greyed out while no mavlink-router runs, and on a host without it the MAVLink switch shows `MAVLink router not installed`.

With Manage router file off on the Node tab, the bridge writes no endpoint and restarts no router, and the linked camera listens on the port and uses the component ids its camera file records.

> While the bridge manages the router file, a linked camera without its endpoint in it has no MAVLink camera or gimbal; the MAVLink adapter logs `<camera>.mavlink  off - no MAVLink router block`.

The MAVLink router section of the Node tab shows the router file path and the file in an editor with two buttons: Save and restart router keeps the previous file as a backup, and Restore router file unlinks the camera and restores the file as it was before the bridge first changed it. Where the bridge cannot write the file, this command prints the endpoint block to add by hand.

```bash
skydroidctl router-endpoints
```

[PX4 integration](src/skydroid_cam_bridge/docs/px4_integration.md#setup) gives the full PX4 setup and the FMU parameters to change.

## Install, update and uninstall

The installer asks only whether to run attached or detached, then installs, builds and enables everything; cameras, networks, branches and web UI access are set in the web UI afterwards. Running it again updates the install.

```bash
cd <workspace>
./install.sh
```

Another account on the host loads the skydroid_msgs types with `source /opt/skydroid_msgs/setup.bash`.

The uninstaller removes the install; [docs/install.md](docs/install.md) lists the options, the exit codes and what the uninstall removes and keeps.

```bash
./uninstall.sh
```

## Logs

The services, the video streams and the setup write their logs to these paths in the workspace.

| Path | Content |
|---|---|
| `run_logs/services/skydroid_bridge/skydroid_bridge.log` | the current core start; `.prev.log` the one before |
| `run_logs/services/skydroid_ros/`, `skydroid_mavlink/` | the same per adapter |
| `run_logs/services/<unit>/prior/` | the 20 most recent starts, numbered in start order |
| `run_logs/video/<camera>_<stream>/`, `run_logs/video_ros/<camera>_<stream>/` | the 20 most recent starts of each video stream of the core and of the ROS adapter |
| `run_logs/video/rtsp_relay/` | the relay server |
| `run_logs/setup/` | the 10 most recent install, update and uninstall attempts |

The services and the web UI also log to the journal.

```bash
journalctl -u skydroid_bridge -f
journalctl -u skydroid_ros -u skydroid_mavlink
journalctl -u skydroid_webui
```
