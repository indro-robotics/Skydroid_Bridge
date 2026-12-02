# ROS interface

This document lists every topic, service, action, parameter and TF frame of the ROS branch, the settings file keys of each camera and the camera settings; the MAVLink branch is in [mavlink_interface.md](mavlink_interface.md). The fields of the custom types, with units and frames, are in the `msg/`, `srv/` and `action/` files of [skydroid_msgs](../../skydroid_msgs/README.md).

The ROS adapter, the service `skydroid_ros.service`, runs the node `/skydroid_cam_bridge` while ROS service on the Node tab or `skydroidctl ros on` has switched it on and any camera has `ros.enabled` true. Names are relative to `/skydroid/<camera>/` unless `ros.namespace` sets another namespace or they start with `/` or `~`, where `<camera>` is the camera's name in its camera file; `ros.names` renames any topic, service or action of the tables below and each image name of a stream, and a name listed in `ros.off` is not created. A camera with `ros.enabled` false has no topic, service, action, parameter, TF frame or image on ROS.

The ROS branch reads the vehicle attitude and position from TF only, as the transform from `tf.world_frame` to `tf.base_frame`, and reads nothing from MAVLink. While that transform is missing or older than `tf.max_age_s`, the bridge computes the camera orientation in the body frame for a level vehicle. Angles are degrees and rates degrees per second, signed as REP 103: roll right side down positive, pitch down positive from the horizon, yaw left positive from the nose. An earth yaw is counterclockwise from the x axis of `tf.world_frame`, which points east where that frame is east-north-up.

TF frames follow REP 103; [TF frames](#tf-frames) lists the frames of each camera.

## Point tracking

The gimbal tracks a 3D point in any TF frame and holds it while the vehicle moves. Publish the point on `gimbal/track` as a `geometry_msgs/PointStamped`: a point in `tf.world_frame` or any other world frame stays on target as the vehicle moves, a point in `tf.base_frame` or another frame fixed to the vehicle turns with it, and a point in the camera's child frame, an optical frame or the rangefinder frame is placed once, at its header stamp. The topic takes reliable delivery with depth 1 from a volatile or transient local publisher; a best-effort publisher is logged as incompatible. A point counts once its publisher has matched the bridge, so a client that publishes a single point first waits until the publisher's subscription count is above 0, as `ros2 topic pub --once` does. A point published before a restart of the bridge or of the camera does not resume its track: the gimbal stays where it is until a new point arrives.

```bash
ros2 topic pub --qos-reliability reliable --qos-durability transient_local /skydroid/<camera>/gimbal/track geometry_msgs/msg/PointStamped "{header: {frame_id: odom}, point: {x: 20.0, y: 5.0, z: 0.0}}"
```

The gimbal holds the point until a new point, a clear, `gimbal/stop`, `gimbal/center` or another command. An empty `frame_id` or a NaN coordinate clears the point and returns the gimbal to the manual mode. A frame without a transform to `tf.world_frame` logs one warning and keeps the last point TF gave.

The camera's own image tracker is a separate feature under `camera/track/`.

## Support

The Support column of the tables below names what the camera's profile must have. A topic, service, action or parameter of a feature the profile lacks is absent.

| Support | Condition | Profiles |
|---|---|---|
| all | none | every profile |
| gimbal | a gimbal axis with PTZ and a rate command | every profile |
| attitude | the attitude stream, GAA | every profile except c01, c01pro |
| feedback | attitude feedback, GAA or the IET view angle | every profile except c01pro |
| angle | an angle command (GAY, GAP, GAM), or GSP with feedback | every profile except c01pro |
| pitch rate only | GSP with neither an angle command nor feedback | c01pro |
| yaw | a steerable yaw axis | c10, c10pro, c11, c12, c12ai, c13, c14, c14pro, c20, generic |
| relative | GDM, or pitch rate only | c01pro, c10, c10pro, c11, c12, c12ai, c13, c14pro, c20 |
| calibrate | the two PTZ calibration steps | c10, c10pro, c11, c12, c12ai, c13, c14pro, c20 |
| trim | the PTZ trims | c10, c10pro, c11, c12, c12ai, c13, c14, c14pro, c20 |
| mount | mount modes | `standard` and `inverted` on c10, c10pro, c11, c12, c12ai, c13, c14, c14pro; `nose` on c01 |
| zoom | DZM | c01pro (in and out only); c11, c12, c12ai, c13 (digital); c14, c14pro (hybrid) |
| zoom steps | DZM with zoom steps | c11, c12, c12ai, c13, c14, c14pro |
| lens | the telephoto and wide lens buttons | c11, c13, c14, c14pro |
| thermal | a thermal palette setting | c12, c12ai, c13, c14, c14pro |
| vignetting | EXT, a thermal stream and the correction in the profile | c12, c12ai, c13, c14, c14pro |
| calibration | a main stream without electronic image stabilisation | every profile except c01, c01pro |
| image tracker | GOT and SUM, or the AI tracker | c11, c12, c12ai, c13, c14pro; C14LITE of c14 |
| AI tracker | the AI channel's tracking function | c12ai, c13, c14pro; C12PRO of c12, C14LITE of c14 |
| AI targets | the AI channel's target list | c12ai, c14pro; C14LITE of c14 |
| landing | the AI channel's precise landing detection | c12ai; C12PRO of c12 |
| rangefinder | SLR | c13, c14, c14pro |
| settings | any camera setting | every profile except generic |
| network | an address change and a model read that verifies it | c01, c01pro, c10pro, c11, c12, c12ai, c13, c14, c14pro |
| clock | TIM | every profile except c20, generic |
| RST, RTF | the tag in the profile `supports` list | no shipped profile |

Capture and record exist on every profile: the System storage target on every profile, the Camera SD card target on c10, c10pro, c11, c12, c12ai, c13, c14 and c14pro.

A service the camera refuses at run time answers `success: false` with the condition and the way out; a topic input logs the same line, throttled. Gimbal motion, mount, calibration, trim and the camera address are served whether the vehicle is armed or not, also while a calibration or a mount setup runs, and the latest command from ROS, MAVLink or the web UI wins.

A disarmed-only service is refused while the vehicle is armed, and while the camera has MAVLink on and no autopilot heartbeat has given the armed state; a camera with MAVLink off runs it.

## Topics in

The node subscribes to these topics per camera, each reliable with depth 10 unless the table names another QoS.

| Topic | Type | Units, frame | Support | Effect |
|---|---|---|---|---|
| `gimbal/rate_cmd` | geometry_msgs/Vector3 | y pitch, z yaw, deg/s | gimbal | manual rate, sent as given; stops after `gimbal.rate_cmd_timeout_s` without a message |
| `gimbal/angle_cmd` | geometry_msgs/Vector3 | y pitch, z yaw, deg, vehicle frame | angle | angle target at `gimbal.slew_dps`; NaN leaves an axis |
| `gimbal/angle` | GimbalAngleCmd | deg, `FRAME_VEHICLE` or `FRAME_EARTH` | angle; yaw for `FRAME_EARTH` | angle target; `slew_dps` 0 or NaN uses `gimbal.slew_dps` |
| `gimbal/track` | geometry_msgs/PointStamped | m, `header.frame_id`; reliable, depth 1 | yaw | points the gimbal at the point ([Point tracking](#point-tracking)) |
| `gimbal/ptz` | std_msgs/String | PTZ name | gimbal | sends one PTZ code |
| `camera/zoom_rate` | std_msgs/Float32 | sign: below 0 out, 0 stop, above 0 in | zoom | continuous zoom at `zoom.continuous_hz`; stops after `zoom.cmd_timeout_s` without a message |
| `zoom_cmd` | std_msgs/String | preset name | zoom; presets zoom steps; `tele`, `wide` lens | `original` (alias `0x`), `1x` to `4x`, `in`, `out`, `tele`, `wide` |
| `camera/track/point` | geometry_msgs/Point | x, y 0 to 1, top-left origin | image tracker | starts the camera's image tracker at the point |

A yaw value sent to a pitch-only gimbal is dropped with a warning and the pitch applied. A pitch rate only gimbal refuses every angle setpoint, on `gimbal/angle_cmd`, `gimbal/angle`, `gimbal/set_angle`, `gimbal/move_relative` and `gimbal/point`, with `refused - pitch rate only on <model>. Send a pitch rate, or up, center or down.`

The `gimbal/ptz` names are `stop`, `up`, `down`, `left`, `right`, `center`, `follow`, `lock`, `follow_lock_toggle`, `trim_x_plus`, `trim_x_minus`, `trim_y_plus`, `trim_y_minus`, `trim_z_plus`, `trim_z_minus`, `trim_clear`, and the aliases `top` (up), `mid` and `back_mid` (center). The mount names (`hoist`, `hoisted`, `inverted`) and the calibration names (`calibrate`, `calibrate_horizontal`, `calibrate_vertical`) are refused with the name of the service to call.

A model answers only the names its profile lists: `follow`, `lock` and `follow_lock_toggle` exist on c10, c10pro, c11, c13, c14 and c14pro, and the c01, c01pro and generic profiles answer `up`, `down` and `center` only. A `gimbal/ptz` `follow` or `lock` sets the gimbal mode as the web switch does, the latest mode sent from either is in force, and a mode sent over ROS is not saved; the bridge sends no mode at connect. The `gimbal/info` limits follow the mount in use.

## Topics out

The node publishes these topics per camera.

| Topic | Type | QoS | Units, frame | Support | Content |
|---|---|---|---|---|---|
| `gimbal/attitude` | geometry_msgs/Vector3Stamped | reliable, depth 10 | x roll, y pitch, z yaw, deg, parent frame | attitude | gimbal attitude at the attitude stream rate |
| `gimbal/state` | GimbalState | reliable, depth 10 | deg, deg/s, parent frame | gimbal | body attitude, earth yaw, quaternions, rates, pointing mode, limit flags, ages, `condition` |
| `gimbal/info` | GimbalInfo | reliable, transient local, depth 1 | deg, deg/s | gimbal | axes, limits, rate unit, install angle, mount modes, tags, capability flags |
| `gimbal/pointing_state` | PointingState | reliable, depth 10 | deg, m, parent frame | gimbal | pointing mode, source, loop, target, error, saturation and staleness flags |
| `gimbal/target` | geometry_msgs/Vector3Stamped | reliable, depth 10 | y pitch, z yaw, deg, parent frame | gimbal | pointing target of the active mode |
| `gimbal/orientation` | geometry_msgs/QuaternionStamped | reliable, depth 10 | `tf.base_frame` | feedback | camera orientation in the body frame |
| `gimbal/orientation_world` | geometry_msgs/QuaternionStamped | reliable, depth 10 | `tf.world_frame` | feedback | camera orientation in the world frame while the TF pose is fresh |
| `camera/status` | CameraStatus | reliable, depth 1 | MB, s, us, child frame | all | link, model, firmware, hardware, gimbal version, uid, ip, stream URLs, recording per target, SD card, capture count, exposure time (-1 unknown) |
| `camera/settings` | CameraSettings | reliable, transient local, depth 1 | per key | settings | every profile setting with the value read from the camera, allowed values, unit, label and lens |
| `camera/zoom` | ZoomState | reliable, transient local, depth 1 | step, factor, deg, child frame | zoom steps | zoom kind (`KIND_DIGITAL`, `KIND_HYBRID`, `KIND_OPTICAL`), step, largest step, factor, lens, field of view |
| `camera/image_captured` | ImageCaptured | reliable, depth 10 | deg, child frame | all | one message per photo: `card` and `host` as `STATE_*`, the host files, the camera orientation, `geotagged` where the camera tagged it with the autopilot position; position NaN |
| `camera/track/status` | TrackStatus | reliable, depth 10 | 0 to 1, deg, stream optical frame | image tracker | state, mode, box, confidence; `source` `top` or `ai` |
| `camera/track/targets` | TrackTargets | reliable, depth 10 | 0 to 1, stream optical frame | AI targets | detected targets with class and confidence |
| `rangefinder/range` | sensor_msgs/Range | reliable, depth 10 | m, rangefinder frame | rangefinder | each laser range read, every 500 ms while the rangefinder is on; +inf when out of range |
| `camera/landing` | LandingDetection | reliable, depth 10 | 0 to 1, deg, visible optical frame | landing | each precise landing result: tag areas, centre, offset angles; NaN where the camera reports none |
| `rangefinder/target` | geometry_msgs/PointStamped | reliable, depth 10 | m, `tf.world_frame` | rangefinder | the ranged point in the world frame |
| `status` | diagnostic_msgs/DiagnosticArray | reliable, depth 10 | | all | the camera state at 1 Hz |
| `recording` | std_msgs/Bool | reliable, depth 10 | | all | true while any target records, on change and at 1 Hz |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | | REP 103 | all | frames below, each while its `tf.frames` switch is true |

The `gimbal/state` field `condition` carries the gimbal watch as one of `CONDITION_UNKNOWN`, `CONDITION_HOLDING`, `CONDITION_NOT_HOLDING`, `CONDITION_PROTECTION` (the motors stopped because the gimbal's motion is blocked), `CONDITION_REPEATING_SETUP`, `CONDITION_NO_ATTITUDE`, `CONDITION_SETTLING`, `CONDITION_CALIBRATING`, `CONDITION_SELF_TEST`, `CONDITION_LIMIT_WARNING` or `CONDITION_BOOT_MODE`; `condition_reported` is true where the camera reported it and false where the watch derived it.

On a model without the AI tracker, `camera/track/status` reports `IDLE` and `COMMANDED` with the commanded point and `feedback_available` false; `TRACKING`, `LOST`, the box and the confidence come from the AI channel.

The `status` entry is named after the namespace without its leading `/`, `skydroid/<camera>` by default, with the model as hardware id. Its level is ERROR while the camera link is down or a gimbal fault is present (motion blocked, not holding, repeating its setup, no attitude), WARN when the attitude stream is more than 1 s old, else OK.

Its values are every key of the camera state, `settings.<key>` per setting, `stream.<stream>` with the relay URL, `camera_stream.<stream>` with the camera URL, `state.attitude_age_s` and `state.position_age_s` with the ages of the TF pose, and `pointing.mode`. The state value `recording_targets` contains each target's state, refusal and host folder use, and `card_s` and `host_s` are the seconds since that target started recording, 0 while it is off. The values `yaw`, `pitch`, `roll` and `limits` follow REP 103.

The image topics `<stream>/image_raw`, `<stream>/image_raw/compressed`, `<stream>/camera_info` and `<stream>/packets` belong to the video node; [video_pipeline.md](video_pipeline.md#topics-and-services) lists them. On a calibrated stream, `<stream>/camera_info` carries the `distortion_model` of the lens model the calibration was solved with: `plumb_bob` with five coefficients for pinhole, `equidistant` with four for fisheye. Without a calibration, or once the zoom leaves step 0, `<stream>/camera_info` still publishes, uncalibrated: `plumb_bob` with five zero coefficients.

### TF frames

The frames of a camera form one tree under its parent frame, `tf.parent_frame`, once the camera reports its attitude. A model without the feedback support reports none, and the bridge publishes no child frame for it. The bridge publishes no transform for the parent frame. A parent frame named in place of `base_link`, such as one at the camera's position on the vehicle, is a frame of the vehicle model with its axes along the vehicle body. After a `tf.frames` switch goes false, a node that already holds its static frame from the bridge keeps that frame until the node or another publisher of the frame restarts.

| Frame | Parent | Kind | Switch | Content |
|---|---|---|---|---|
| `tf.child_frame`, else `<camera>_camera_link` | parent frame | dynamic | `tf.frames.child` | camera orientation in FLU for every mount, x along the optical axis |
| `video.streams.<stream>.optical_frame`, else `<camera>_<stream>_optical` | child frame | static | `tf.frames.optical` | z forward, x right, y down; one per profile stream |
| `tf.rangefinder_frame`, else `<camera>_rangefinder` | child frame | static | `tf.frames.rangefinder` | laser axis along x; rangefinder models only |

## Services

The node offers these services per camera.

| Service | Type | Support | Effect |
|---|---|---|---|
| `gimbal/set_angle` | SetGimbalAngle | angle | angle target; answers the applied angles and whether they were clamped |
| `gimbal/move_relative` | MoveGimbalRelative | relative | moves yaw and pitch by the given degrees from the current angle; speed 0 uses `gimbal.slew_dps` |
| `gimbal/hold_heading` | std_srvs/SetBool | yaw | true holds the current camera heading and pitch; false returns to the manual mode |
| `gimbal/center` | std_srvs/Trigger | gimbal | PTZ center; ends any pointing mode |
| `gimbal/point_down` | std_srvs/Trigger | gimbal | the camera's down command, the angle form where the model has none; refused on the inverted mount; ends any pointing mode |
| `gimbal/stop` | std_srvs/Trigger | gimbal | stops motion and ends any pointing mode |
| `gimbal/calibrate` | GimbalCalibrate | calibrate | `CALIBRATE` (alias `GYRO`) runs horizontal then vertical, `HORIZONTAL` and `VERTICAL` one each; `gimbal/state` reports the progress |
| `gimbal/trim` | GimbalTrim | trim | `AXIS_X`, `AXIS_Y`, `AXIS_Z` by signed steps, or `CLEAR`; the reply carries the camera's answer, or sent where none comes |
| `gimbal/set_mount` | SetMount | mount | `STANDARD`, `INVERTED` or `NOSE` per `gimbal/info` `mount_modes`; sent once, restarts the gimbal setup and sets both stream flips |
| `capture` | std_srvs/Trigger | all | one photo on the camera's ticked targets; the reply names the targets and the host files |
| `camera/capture` | Capture | all | `count` photos every `interval_s`; count 0 runs until `camera/capture_stop` |
| `camera/capture_stop` | std_srvs/Trigger | all | ends an interval capture |
| `camera/capture_to` | CaptureTo | all | one photo on `TARGET_CARD`, `TARGET_HOST` or `TARGET_BOTH`; answers `card` and `host` as `STATE_OFF`, `STATE_ON`, `STATE_REFUSED` or `STATE_ABSENT`, and the host files |
| `record`, `camera/record` | std_srvs/SetBool | all | true starts, false stops the targets the camera's `recording.card` and `recording.host` select; the reply names each target and the refusal |
| `record_toggle` | std_srvs/Trigger | all | stops every target while any records, else starts every selected target |
| `camera/record_to` | RecordTo | all | starts or stops `TARGET_CARD`, `TARGET_HOST` or `TARGET_BOTH`; answers the state per target |
| `camera/set_zoom` | SetZoom | zoom steps | `TYPE_PRESET` 0 original or 1 to 4 x, `TYPE_STEP`, `TYPE_FACTOR`, `TYPE_PERCENT` 0 to 100, `TYPE_LENS`; answers the step and factor reached |
| `camera/set_palette` | SetPalette | thermal | thermal palette; updates `settings.palette` |
| `camera/get_setting` | GetSetting | settings | one setting read from the camera now |
| `camera/set_setting` | SetSetting | settings | one setting; answers the camera readback |
| `camera/set_settings` | SetSettings | settings | several settings, one frame per tag; answers the failed keys and the readback of each written key |
| `camera/list_settings` | ListSettings | settings | every setting with value, allowed values and unit; `reload` re-reads the camera first |
| `camera/correct_vignetting` | std_srvs/Trigger | vignetting | one thermal vignetting correction; the reply names the camera's answer |
| `camera/track/start` | TrackStart | image tracker; AI tracker for `MODE_RECTANGLE`; c14pro for `MODE_INDEX` | starts the image tracker; a rectangle without the AI channel tracks its centre and answers `approximated` |
| `camera/track/stop` | std_srvs/Trigger | image tracker | ends the image tracker |
| `camera/track/ai_enable` | std_srvs/SetBool | AI tracker | AI recognition on or off; the reply states when only cancel took effect |
| `rangefinder/measure` | MeasureRange | rangefinder | one range and the world point; success false out of range |
| `rangefinder/enable` | std_srvs/SetBool | rangefinder | true reads the range every 500 ms, each read on `rangefinder/range`; saved to the camera file |
| `system/info` | GetSystemInfo | all | model, firmware, hardware, gimbal version, uid, ip, gateway |
| `network/set` | SetNetwork | network | moves the camera to `ip` and verifies it there within 30 s; an empty gateway keeps the camera's own where it is in the new subnet, else takes host 11 of that subnet; `confirm` true required; renames the camera file |
| `network/reset` | std_srvs/Trigger | RST | resets the camera network configuration; refused while the vehicle is armed or the camera records |
| `camera/reboot` | std_srvs/Trigger | RTF | reboots the camera; refused while the vehicle is armed or the camera records |
| `<stream>/set_camera_info` | sensor_msgs/SetCameraInfo | calibration stream | stores the calibration with the image orientation; published from the camera's next start |
| `sync_time` | std_srvs/Trigger | clock | sets the camera clock to the host clock |
| `refresh` | std_srvs/Trigger | all | re-reads every setting and republishes `camera/settings` |
| `firmware/status` | GetFirmwareStatus | all | installed camera and gimbal versions, matching index entries and stored images; `check_server` queries the server |

No service starts or stops a stream: every profile stream runs while the core service runs.

> `camera/reboot` can also restore the camera's factory settings: after a reboot, call `refresh` and check `camera/settings`.

## Actions

The node offers these actions per camera.

| Action | Type | Support | Effect |
|---|---|---|---|
| `gimbal/point` | PointGimbal | angle; refused without the attitude stream | moves to the goal angle; feedback is the error; succeeds inside `tolerance_deg` (1 deg when 0), fails at `timeout_s` (10 s when 0) or when another command takes the gimbal |
| `firmware/push` | PushFirmware | all | pushes a stored, server or file image; `confirm` true required; feedback is the state and percent; cannot be cancelled |

## Parameters

The node declares these parameters per camera, as `<prefix>.<key>`, where `<prefix>` is the camera's `ros.param_prefix`, the camera name while it is empty.

| Key | Type | Default | Set | Function |
|---|---|---|---|---|
| `gimbal.track.min_horiz_m` | double | 2.0 | yes, 0 or more | the camera file key of the same name |
| `recording.card`, `recording.host` | bool | as the file key | yes, true or false | the camera file keys of the same name |
| `tf.base_frame`, `tf.parent_frame`, `tf.child_frame`, `tf.frames.child`, `tf.frames.optical`, `tf.frames.rangefinder`, `tf.world_frame`, `tf.max_age_s` | per key | as the file key | read only | the camera file keys of the same name |
| `settings.<key>` | per setting | camera readback | yes, per setting | one camera setting as the camera reports it ([Settings](#settings)) |

A set of `gimbal.track.min_horiz_m` applies at once and is saved to the camera file. A set of `recording.card` or `recording.host` ticks or clears Camera SD card or System storage on the camera view and is saved to the camera file; a box changed on the camera view sets the parameter. A model without the target has no such parameter. A set of `settings.<key>` writes the camera; when the camera refuses one key of a set, the keys of that set already written return to their previous values. A set of a read-only key answers the configuration page as the way to change it; `gimbal.track.min_horiz_m` is absent on a profile without the yaw support.

The launch file `ros2 launch skydroid_cam_bridge bridge.launch.py config_dir:=<config-dir>` runs the core, both branches and the ROS surfaces in one process, with a node of the same name and the same parameters, each under the camera name whatever `ros.param_prefix` sets; a settings folder in use by the core service or another node is refused. That node also offers the stream `alive` topics, the `<stream>/video/status` and `~/video/status_all` services ([video_pipeline.md](video_pipeline.md#topics-and-services)) and the media services below.

| Service | Type | Effect |
|---|---|---|
| `media/list` | ListMedia | files of `STORAGE_SYSTEM` (System storage) or `STORAGE_CAMERA` (the card), newest first; `rescan` re-reads the listing |
| `media/fetch` | FetchMedia | copies card files into the camera's `pictures` or `videos` folder of the media folder |
| `media/delete` | DeleteMedia | deletes files; `confirm` true required |

## Settings file keys

The settings folder `~/.config/skydroid_bridge` of the service user contains the node file `node.yaml` and one camera file per camera in `cameras/`, named `<camera-ip>_<port>.yaml`; the configuration page, ROS and MAVLink write them. A camera file is built from its model's defaults and read at the camera's start, and the web UI offers `Restart <camera> to apply` after a change that takes effect at a restart; the mount, the install angle, the capture targets, the settings and the identity apply at once. The `mavlink` keys are listed in [mavlink_interface.md](mavlink_interface.md#camera-file-keys) and the `video` keys in [video_pipeline.md](video_pipeline.md#camera-file-keys).

### Camera file

A camera file contains `name`, the camera's name, and `origin`, the model and the defaults version it was built from. These keys of a camera file select the profile, the control link and the ROS branch.

| Key | Type | Default | Function |
|---|---|---|---|
| `profile` | string | generic | profile name under `config/profiles/`, or an absolute path |
| `ip` | string | profile `default_ip` | camera address |
| `port` | int | profile | port of the camera commands; the gimbal port on a model with a separate camera link |
| `transport` | string | profile | link of the camera commands, `udp` or `tcp` |
| `camera_port` | int | profile | camera control port for D, M and E frames; no shipped profile sets it |
| `camera_transport` | string | profile | camera control link, `udp` or `tcp` (c20) |
| `ros.enabled` | bool | true | false: no topics, services, parameters, TF frames, actions or images for this camera |

### ROS branch keys

These keys belong to the ROS branch: they name the camera's topics and services, place the gimbal in TF, name the frames the vehicle pose is read from and tune the tracked point. A change of a `ros` or `tf` key, `ros.enabled` included, rebuilds the camera's ROS topics, services and images and leaves the camera link running.

| Key | Type | Default | Units | Function |
|---|---|---|---|---|
| `ros.namespace` | string | '' | | prefix of every relative name of the camera; `/skydroid/<camera>` by default |
| `ros.param_prefix` | string | '' | | prefix of the camera's parameter names, a letter then letters, digits or `_`; the camera name by default |
| `ros.names` | map | {} | | default name to name for each topic, service, action, stream base or `<stream>/<name>` that differs; a name with a leading `/` is full |
| `ros.off` | string[] | [] | | default names of the topics, services and actions the camera does not create, `<stream>/alive`, `<stream>/video/status`, `<stream>/camera_info` and `<stream>/set_camera_info` included |
| `tf.base_frame` | string | base_link | | vehicle body frame; the vehicle attitude and position are read from it; neither is read while it is empty |
| `tf.parent_frame` | string | base_link | | frame the gimbal turns in, axes along the vehicle body |
| `tf.child_frame` | string | '' | | frame that turns with the gimbal; `<camera>_camera_link` by default |
| `tf.rangefinder_frame` | string | '' | | rangefinder frame; `<camera>_rangefinder` by default; rangefinder models only |
| `video.streams.<stream>.optical_frame` | string | '' | | optical frame of the stream's images; `<camera>_<stream>_optical` by default |
| `tf.frames.child`, `tf.frames.optical`, `tf.frames.rangefinder` | bool | true | | publishes the child frame, the optical frames, the rangefinder frame |
| `tf.world_frame` | string | odom | | world frame of the vehicle position, of tracked points and of the world quaternion |
| `tf.max_age_s` | double | 0.3 | s | oldest transform accepted for the vehicle pose and a tracked point |
| `gimbal.track.min_horiz_m` | double | 2.0 | m | below this horizontal distance to the tracked point the yaw is held |
| `state.position_hold_s` | double | 5.0 | s | a tracked point keeps its bearing this long after the TF pose goes stale, then the gimbal stops |

A camera is active while it creates at least one name: a topic, service or action of the tables, `<stream>/alive`, `<stream>/video/status` or `<stream>/set_camera_info` not in `ros.off`, `<stream>/image_raw`, `<stream>/image_raw/compressed` or `<stream>/packets` while its switch `raw`, `compressed` or `packets` is on, or `<stream>/camera_info` while it is not in `ros.off` and `raw` or `compressed` of its stream is on. An active camera holds its namespace, every name under it and each of its own names, switched on or off, with `ros.enabled` true or false. Another active camera is refused when its namespace equals, contains or lies under that namespace, or when one of its names equals a held name or lies under the namespace. A camera with every name switched off holds no namespace and no name. The names of one camera differ from each other, switched on or off, and two cameras never share a parameter prefix, a child frame, an optical frame or a rangefinder frame.

### Camera keys

These keys belong to the camera and apply to commands from every surface.

| Key | Type | Default | Units | Function |
|---|---|---|---|---|
| `gimbal.slew_dps` | double | 8.0 | deg/s | speed of every angle command, 0.5 to 63.5 |
| `gimbal.rate_max_dps` | double | 60.0 | deg/s | rate of a full web joystick deflection, 1 to 63.5 |
| `gimbal.rate_zoom_scaled` | bool | true | | divides `gimbal/rate_cmd` and MAVLink rates by the zoom factor and slows the web joystick with the zoom |
| `gimbal.rate_cmd_timeout_s` | double | 0.5 | s | `gimbal/rate_cmd` or MAVLink rate silence that stops the gimbal |
| `gimbal.follow.time_constant_s` | double | 0.0 | s | soft follow time constant; 0 is the native follow |
| `gimbal.follow.deadband_deg` | double | 0.0 | deg | vehicle yaw change soft follow ignores, 0 to 180 |
| `gimbal.mount` | string | profile first mode | | `hoisted` (Standard), `inverted` or `nose` per `gimbal/info` `mount_modes`; written by the mount control and `gimbal/set_mount` |
| `gimbal.follow_mode` | string | follow | | Follow or Lock as last set |
| `zoom.continuous_hz` | double | 25.0 | Hz | DZM step rate of continuous zoom |
| `zoom.cmd_timeout_s` | double | 0.5 | s | `camera/zoom_rate` silence that stops the zoom |
| `rangefinder.enabled` | bool | false | | true reads the laser range every 500 ms; written by the rangefinder switch and `rangefinder/enable` |
| `capture.geotag_on_camera` | bool | false | | captures through the AI channel with the autopilot position (c14, MAVLink on) |
| `recording.card` | bool | true | | Camera SD card ticked: photos and recordings that name no target go to the card |
| `recording.host` | bool | false | | System storage ticked: photos and recordings that name no target go to the media folder |
| `recording.streams` | string[] | [] | | streams a capture without a screen behind it saves; the main stream by default |
| `top.header_fallback` | bool | true | | resends once with the other header case after ERE or timeout |
| `top.local_port` | int | any free port | | bridge UDP port of the camera command link; 5000 the vendor RC port |
| `ai.local_port` | int | 1030 | | AI channel UDP port on the bridge, assigned by the bridge from 1030, one per camera; the camera port comes from the profile |
| `ai.install_angle_deg` | double | profile, else 30 | deg | install angle, 20 to 60 (c01, c01pro) |
| `media.port` | int | profile card port, then 2121, then 21 | | card server port |
| `media.cache_mb` | int | 500 | MB | thumbnail cache cap |

A mount change sets both visible stream flips with it, on for Inverted and off for Standard. System storage saves pictures into `<media-folder>/<camera-folder>/pictures/` and videos into `<media-folder>/<camera-folder>/videos/`, one file per saved stream; the replies and `camera/image_captured` name every file in `host_files`, main stream first. The pointing loop, the rate frame, the attitude report rate, the yaw sign keys and `cap_crlf` are profile keys.

### Camera identity

Each camera file carries an `identity` mapping that the bridge fills the first time the camera answers and refreshes at a link-up.

| Key | Type | Function |
|---|---|---|
| `identity.model` | string | MOD reply |
| `identity.last_ip` | string | address of the last link-up or rediscovery |
| `identity.last_seen` | string | UTC time of the last link-up, `2026-10-26T14:03:11Z` |
| `identity.pinned_ip` | string | address the camera belongs on; none by default |

When the link is lost, the bridge searches every address of `discovery.subnets`, the recorded and pinned addresses and the profile `default_ip`, with `discovery.enabled` on or off, and offers the sole reply of the recorded model as `<camera> found at <address>`; Follow moves the camera file, control, video and preview to that address. A different model at the configured address is a collision, shown on the camera view.

A camera found away from `identity.pinned_ip` gets an offer in its Camera section on the configuration page to write the pinned address back.

### Node keys

These keys of the node file apply to every camera; the `web` keys belong to the web UI and the `mavlink.camera_definition` keys to the MAVLink branch. A node file that holds only some keys is valid, from the core's first start on: every absent key takes its default.

| Key | Type | Default | Function |
|---|---|---|---|
| `ros.enabled` | bool | false | the ROS adapter switch |
| `mavlink.enabled` | bool | false | the MAVLink adapter switch |
| `ros.domain_id` | int | 0 | ROS domain of the ROS adapter, 0 to 101 |
| `ros.local_only` | bool | false | true keeps the ROS topics and services on the host |
| `discovery.enabled` | bool | true | searches `discovery.subnets` at start and every 30 s and creates a camera file per camera found |
| `discovery.subnets` | string[] | 192.168.144.0/24 | subnets searched, also for a listed camera after a link loss |
| `discovery.timeout_s` | double | 0.3 | search reply wait, above 0 and up to 5 s |
| `discovery.name_prefix` | string | cam | found cameras are named `<name_prefix>_<last-octet>` |
| `control_plane.path` | string | '' | path of the core's control socket; the standard location by default |
| `recording.folder` | string | ~/skydroid_media | media folder of every camera: an absolute path or one starting with `~` |
| `recording.max_mb` | int | 0 | size cap of the media folder, MB; System storage saving is refused or stopped at it; 0 no cap |
| `recording.segment_s` | int | 60 | video file length, s, 1 to 3600 |
| `recording.format` | string | mp4 | video file type, `mp4` or `mkv` |
| `recording.min_free_mb` | int | 500 | free disk space below which System storage saving is refused, MB |

[README.md](../README.md#ros-network) gives the shell side of the ROS domain and Local only.

## Settings

Each setting is the parameter `<prefix>.settings.<key>` and a key of `camera/set_setting`. A profile without the setting has no such parameter. A changed setting is saved to the camera file; a connect reads the camera and writes no setting.

| Key | Values | Profiles |
|---|---|---|
| `palette` | `white_hot` `sepia` `ironbow` `rainbow` `night` `aurora` `red_hot` `jungle` `medical` `black_hot` `glory_hot` | c12, c12ai, c13, c14, c14pro |
| `video.flip_h`, `video.flip_v` | true, false | c01, c01pro, c10, c10pro, c11, c12, c12ai, c13, c14, c14pro |
| `video.bitrate_kbps` | 1024, 2048, 4096, 8192 kbit/s | c01, c01pro, c10, c10pro, c11, c12, c12ai, c13, c14, c14pro |
| `stream.resolution` | `720p` `1080p` | c14pro; the model strings C12PRO of c12 and C14LITE of c14 |
| `stream.encoding` | `h265` `h264` | c14pro; the model strings C12PRO of c12 and C14LITE of c14 |
| `osd` | true, false | c10pro, c11, c12, c12ai, c13, c14, c14pro |
| `led` | true, false | c10, c10pro, c20 |
| `ai.landing` | `off` `large` `small` `surrounding` | c12ai; C12PRO of c12 |
| `image.style` | 0 custom, 1 standard, 2 bright, 3 vivid; no custom on c12, c12ai, c13 | c01pro, c11, c12, c12ai, c13 |
| `image.hdr` | `hdr` `line` | c11 |
| `thermal.auto_shutter_s` | 5 to 100 s | c13, c14pro |
| `thermal.scene` | `general` `patrol` `manual` `low_temp` `linear` `low_contrast` `high_contrast` `highlight` `rescue` `urban` `temp_measure` `outdoors` | c13, c14pro |

On a model with `standard` and `inverted` mounts the mount sets both flips. A c14 that answers the model string C14LITE also has `led` and has no `palette`. No profile has a frame rate or keyframe interval setting. The encoder settings `video.bitrate_kbps`, `stream.resolution` and `stream.encoding` write like any other setting; the video node follows a stream encoding change at its next stream start.
