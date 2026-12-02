# MAVLink interface

This document lists every MAVLink message and command the MAVLink branch sends or handles for one camera, the camera definition it serves, its camera file keys and what QGroundControl (QGC) and PX4 do with each. The FMU parameters and the link check are in [px4_integration.md](px4_integration.md), and the ROS branch in [ros_interface.md](ros_interface.md).

The MAVLink branch presents a camera without MAVLink support as a MAVLink camera and gimbal device, which the flight controller, QGC and planned missions drive; it reads nothing from ROS. The MAVLink adapter, the service `skydroid_mavlink.service`, runs the branch while MAVLink service on the Node tab or `skydroidctl mavlink on` has switched it on. A core restart drops both components and rebuilds them when the core is up again.

## Compatibility

The MAVLink branch has these requirements.

| Side | Requirement |
|---|---|
| Protocol | MAVLink 2, common dialect; camera protocol v2 with a camera definition and PARAM_EXT settings; gimbal protocol v2 as a gimbal device under the autopilot's gimbal manager |
| Autopilot | PX4 1.13 or later (gimbal manager, camera trigger, DO_SET_ROI_LOCATION) |
| Ground station | QGC 4.4 or later for the camera and gimbal controls; QGC 5.0 or later configures the H.265 streams automatically |
| Router | mavlink-router v4 or later, one managed UDP endpoint per bridge |
| Camera models | every profile of the root README's [Compatibility](../../../README.md#compatibility) table; the capability flags per model are listed under CAMERA_INFORMATION below |

One camera at a time is linked to MAVLink, selected in the Camera list of the MAVLink section on the Node tab. The linked camera is two components on the vehicle's system id, a camera (`mavlink.camera_component_id`) and a gimbal device (`mavlink.gimbal_component_id`), each sending HEARTBEAT at 1 Hz over MAVLink 2. The system id comes from the autopilot heartbeat; until the first one arrives the link sends nothing, heartbeats included.

The bridge listens for the camera's autopilot link on 127.0.0.1 at `mavlink.endpoint.port`, the port the camera's mavlink-router block sends to ([px4_integration.md](px4_integration.md#mavlink-router-block)), and answers the sender of the last message it received.

## Camera file keys

These keys of a camera file configure its MAVLink branch; they are never ROS parameters. The MAVLink section of the Node tab sets them with Apply: Camera links one camera, and Listening port, Camera component id and Gimbal component id set its port and ids. `skydroidctl config set --camera <camera>` sets each of them with the same checks and prints, after the written key, the lines the Apply confirmation lists. Each change applies whether the vehicle is armed or not; while the camera's autopilot link is active, with an autopilot heartbeat within the last 5 s, the Apply confirmation adds `<camera> autopilot link active.`

| Key | Type | Default | Function |
|---|---|---|---|
| `mavlink.enabled` | bool | false | true on the camera linked to MAVLink, false on every other camera |
| `mavlink.endpoint.port` | int | 14580 | UDP port the camera's router block sends to, 1024 to 65535 |
| `mavlink.camera_component_id` | int | 100 | camera component id, 100 to 105 |
| `mavlink.gimbal_component_id` | int | 154 | gimbal device component id, 154 or 171 to 175 |

The port and the ids come from the camera's managed router block, which the bridge writes with the values of the camera file, and a linked camera without a block has no MAVLink component. A value another endpoint of the router file or another camera holds is replaced by the next free one, and the core log names both. With Manage router file off on the Node tab, they come from the camera file as written: a port outside 1024 to 65535 or among the video relay ports, a camera id outside 100 to 105 or a gimbal id outside 154 and 171 to 175 gives the camera no MAVLink component, and the core log names the key. QGC and PX4 camera_trigger reach the camera at every camera id from 100 to 105; PX4 missions send some items to 100 only ([px4_integration.md](px4_integration.md#bridge-requirements)).

These node keys configure the camera definition server.

| Key | Type | Default | Function |
|---|---|---|---|
| `mavlink.camera_definition.http_port` | int | 8780 | TCP port of the camera definition server |
| `mavlink.camera_definition.host` | string | '' | address the ground station fetches the definition and the relay from; the first network address of the host by default |

## Addressing

A message for system 0 or the vehicle's system id and for the component's own id is handled. A command for component 0 is handled or ignored per this table.

| Command at target component 0 | Handling |
|---|---|
| DO_MOUNT_CONTROL, DO_MOUNT_CONFIGURE, DO_GIMBAL_MANAGER_PITCHYAW, DO_GIMBAL_MANAGER_CONFIGURE | ignored, no ACK |
| DO_SET_ROI_LOCATION, DO_SET_ROI_WPNEXT_OFFSET, DO_SET_ROI_NONE, DO_SET_ROI | ignored, no ACK |
| DO_SET_CAM_TRIGG_DIST, DO_SET_CAM_TRIGG_INTERVAL, DO_TRIGGER_CONTROL | ignored, no ACK |
| REQUEST_MESSAGE, SET_MESSAGE_INTERVAL for a gimbal device message | executed by the gimbal device |
| SET_CAMERA_FOCUS, STORAGE_FORMAT | ignored, no ACK; UNSUPPORTED when targeted |
| every other command of the camera component table | executed by the camera component |
| any other command | ignored, no ACK |

Every handled command gets COMMAND_ACK from the component it addressed: ACCEPTED, UNSUPPORTED when the model lacks the function, FAILED when the camera refused or failed, DENIED while the camera link is down or a condition refuses it. A gimbal command before the first gimbal attitude of a link-up answers TEMPORARILY_REJECTED; the ground station retries.

## Camera component

The camera component carries capture, recording, zoom, tracking, storage, video stream and settings traffic.

### Commands

The camera component handles these commands.

| Command | Bridge action | QGC or PX4 use |
|---|---|---|
| REQUEST_MESSAGE; legacy REQUEST_CAMERA_INFORMATION, REQUEST_CAMERA_SETTINGS, REQUEST_CAMERA_CAPTURE_STATUS, REQUEST_STORAGE_INFORMATION, REQUEST_VIDEO_STREAM_INFORMATION, REQUEST_VIDEO_STREAM_STATUS | sends the requested message once; CAMERA_IMAGE_CAPTURED by index from the last 64 photos, the newest for -1 | QGC camera discovery and panel refresh |
| SET_MESSAGE_INTERVAL | streams CAMERA_SETTINGS, STORAGE_INFORMATION, CAMERA_CAPTURE_STATUS, VIDEO_STREAM_STATUS, CAMERA_FOV_STATUS, CAMERA_TRACKING_IMAGE_STATUS, CAMERA_TRACKING_GEO_STATUS and DISTANCE_SENSOR at the interval; -1 stops, 0 is the default | QGC capture timer and tracking overlay |
| IMAGE_START_CAPTURE | one photo, or `p3` photos every `p2` s (0 until stop, `p2` at least 0.5 s) | QGC shutter and time-lapse; PX4 camera_trigger shots carry the sequence in `p4` |
| IMAGE_STOP_CAPTURE | ends an interval capture | QGC time-lapse stop |
| DO_DIGICAM_CONTROL | one photo when `p5` is 1 | PX4 camera_trigger, sent with every IMAGE_START_CAPTURE |
| VIDEO_START_CAPTURE | starts recording; `p2` sets the CAMERA_CAPTURE_STATUS rate until the stop | QGC record button |
| VIDEO_STOP_CAPTURE | stops recording | QGC record button |
| DO_CONTROL_VIDEO | `p4` 1 or 2 records, 0 stops; `p2` is ignored | imported missions |
| VIDEO_START_STREAMING | VIDEO_STREAM_STATUS; DENIED while the camera link is down; writes no camera setting | QGC stream switch |
| VIDEO_STOP_STREAMING | UNSUPPORTED: the video output is always on | QGC stream switch |
| SET_CAMERA_MODE | stores the mode from `p2` and echoes it in CAMERA_SETTINGS and `CAM_MODE` | QGC photo and video toggle; every survey sends mode 2 |
| SET_CAMERA_ZOOM | `ZOOM_TYPE_STEP` one step; `ZOOM_TYPE_CONTINUOUS` zooms until value 0 or the full travel; `ZOOM_TYPE_RANGE` to `p2` percent of the largest step; `ZOOM_TYPE_FOCAL_LENGTH` UNSUPPORTED without an optical zoom of known focal range | QGC zoom slider and press-and-hold buttons |
| CAMERA_TRACK_POINT | tracks the point `p1`, `p2` (0 to 1) | QGC click on video |
| CAMERA_TRACK_RECTANGLE | tracks the rectangle with the AI channel, else its centre | QGC drag on video |
| CAMERA_STOP_TRACKING | ends tracking | QGC stop tracking |
| RESET_CAMERA_SETTINGS | with `p1` 1: IN_PROGRESS, writes every definition parameter's default, re-reads the settings, then ACCEPTED or FAILED | QGC Reset Camera Defaults |
| SET_CAMERA_FOCUS, SET_CAMERA_SOURCE, STORAGE_FORMAT | UNSUPPORTED | QGC shows no focus control; format answers a refusal |

A capture or recording command goes to the targets the camera's Camera SD card and System storage boxes select (`recording.card`, `recording.host`): UNSUPPORTED where the model has neither target, DENIED while neither is ticked. A photo to System storage alone needs no camera link.

### Messages sent

The camera component sends these messages.

| Message | Sent when | Content | QGC or PX4 use |
|---|---|---|---|
| HEARTBEAT | 1 Hz | MAV_TYPE_CAMERA | QGC camera manager; PX4 camera_status |
| CAMERA_INFORMATION | on request | vendor, model, firmware, focal length, sensor size, resolution from the profile, capability flags, definition URI and version, gimbal device id | QGC camera page |
| CAMERA_SETTINGS | on request, at its interval, after each mode or zoom change | mode, zoom level `100 * step / step_max` | QGC zoom slider and mode toggle |
| CAMERA_FOV_STATUS | on request, after each CAMERA_SETTINGS, at its interval | field of view at the current zoom, camera earth quaternion, camera and image centre position | QGC click-to-point |
| CAMERA_CAPTURE_STATUS | on request, at its interval, on a recording change, after each capture command | recording state and time, image interval, free card space, image count | QGC record timer and photo count |
| CAMERA_IMAGE_CAPTURED | after each photo from any surface, while the autopilot global position is known | lat, lon, AMSL and relative altitude, UTC time, camera earth quaternion, index, result, first System storage file | QGC photo count; PX4 log |
| STORAGE_INFORMATION | on request, at its interval, on card insert or removal | `microSD`, total, used and free MB, status; NOT_SUPPORTED without SDC | QGC storage line |
| VIDEO_STREAM_INFORMATION | on request | one per profile stream, URI and type as below | QGC video receiver |
| VIDEO_STREAM_STATUS | on request, at its interval | running flag while the camera link is up, resolution, frame rate, bitrate, rotation, field of view | QGC video status |
| CAMERA_TRACKING_IMAGE_STATUS | on request, at its interval | idle, or the commanded point or rectangle, normalized; on a model with the AI tracker, the box of the tracked target the camera reports | QGC tracking overlay |
| CAMERA_TRACKING_GEO_STATUS | on request, at its interval, on a rangefinder model | ranged target position and distance | PX4 log and other ground stations; QGC ignores it |
| DISTANCE_SENSOR | each range read while the rangefinder is on (every 500 ms), or at the interval a ground station sets instead, and on request, on a rangefinder model | laser range, custom orientation; no distance while the rangefinder is off | PX4 log; PX4 does not fuse it |
| PARAM_EXT_VALUE, PARAM_EXT_ACK | after PARAM_EXT requests, after a setting change from any surface | the camera definition parameters | QGC camera settings panel |

| CAMERA_INFORMATION flag | Set when | Profiles |
|---|---|---|
| CAPTURE_IMAGE, CAN_CAPTURE_IMAGE_IN_VIDEO_MODE | a photo target | every profile |
| CAPTURE_VIDEO, CAN_CAPTURE_VIDEO_IN_IMAGE_MODE | a record target | every profile |
| HAS_BASIC_ZOOM | a digital or hybrid zoom | c01pro, c11, c12, c12ai, c13, c14, c14pro |
| HAS_BASIC_FOCUS | an optical zoom | no shipped profile |
| HAS_VIDEO_STREAM | a profile stream | every profile |
| HAS_TRACKING_POINT | GOT and SUM | c11, c12, c12ai, c13, c14pro |
| HAS_TRACKING_RECTANGLE | GOT and SUM, or the AI tracker | c11, c12, c12ai, c13, c14pro, and a c14 that answers C14LITE |
| HAS_TRACKING_GEO_STATUS | point tracking and SLR | c13, c14pro |
| HAS_MODES | never; QGC offers photo and video in every mode | none |

A shot that arrived from PX4 camera_trigger (IMAGE_START_CAPTURE with a finite `p4`) gets no CAMERA_IMAGE_CAPTURED from the bridge; PX4 reports that shot when `CAM_CAP_REPORT` is 1. Copies of one shot are recognized by the trigger sequence `p4`, or by a 0.5 s spacing when `p4` is absent. A mission single shot, DO_DIGICAM_CONTROL then IMAGE_START_CAPTURE, takes one photo ([px4_integration.md](px4_integration.md#commanding-the-gimbal-and-camera)).

VIDEO_STREAM_INFORMATION advertises the bridge's relay of the stream, `rtsp://<host-address>:8554/<camera>/<stream>` with type RTSP, on the camera definition address while the relay serves it, else the camera's own RTSP address. While the stream has a Forward video to target, it advertises the port of the first target as a decimal string (for example `5600`), or `udp://<group>:<port>` (`udp265://` for H265) for a multicast target, with type RTPUDP and encoding H264 or H265; QGC receives the stream on that port.

### Camera definition

While a camera is linked to MAVLink, the bridge serves the camera definition of the profile at `http://<host-address>:<http-port>/<camera>.xml`, where the port and the address are Camera definition port and Camera definition address on the Node tab (`mavlink.camera_definition.http_port`, `mavlink.camera_definition.host`). CAMERA_INFORMATION carries the URI and the definition version. QGC loads the definition once per camera connection, and a changed definition reaches QGC only after QGC reconnects or the camera heartbeat stops for more than 5 s.

[config/camera_definitions/README.md](../config/camera_definitions/README.md) maps each definition parameter to its setting key.

| Message | Bridge action |
|---|---|
| PARAM_EXT_REQUEST_LIST | PARAM_EXT_VALUE for every definition parameter |
| PARAM_EXT_REQUEST_READ | PARAM_EXT_VALUE for one parameter |
| PARAM_EXT_SET | PARAM_EXT_ACK, as below |

PARAM_EXT_SET answers ACCEPTED at once for the current value and VALUE_UNSUPPORTED for an unknown parameter, a read-only field, a wrong type or an unknown option; otherwise IN_PROGRESS, the camera write, then ACCEPTED, VALUE_UNSUPPORTED or FAILED, and dependent parameters follow an ACCEPTED write as PARAM_EXT_VALUE. `CAM_MODE` set through PARAM_EXT is the same stored mode as SET_CAMERA_MODE. A setting PARAM_EXT_SET writes is saved to the camera file, as every change from any surface; a connect reads the camera and writes no setting.

## Gimbal device component

The gimbal device component receives the PX4 gimbal manager setpoints and reports the gimbal attitude. PX4's gimbal manager controls region of interest and mission pointing: it converts them into the device setpoints below, and the bridge sends no gimbal manager command.

### Messages handled

The gimbal device component handles these messages.

| Message | Bridge action | Sender |
|---|---|---|
| GIMBAL_DEVICE_SET_ATTITUDE | setpoint into the pointing loop as mode MAVLINK, acted on only when it changes by more than 0.1 deg or its flags change | PX4 gimbal manager, replayed at 5 Hz |
| GIMBAL_MANAGER_STATUS | records the manager and the primary controller for the status flags | PX4 |
| REQUEST_MESSAGE | GIMBAL_DEVICE_INFORMATION once; GIMBAL_DEVICE_ATTITUDE_STATUS once | PX4, QGC |
| SET_MESSAGE_INTERVAL | GIMBAL_DEVICE_ATTITUDE_STATUS at the interval; UNSUPPORTED for any other message | PX4, QGC |
| DO_MOUNT_CONTROL, targeted | NEUTRAL or RETRACT centres, MAVLINK_TARGETING points; other modes UNSUPPORTED | PX4 |
| DO_GIMBAL_MANAGER_PITCHYAW, targeted | angles or rates | PX4 |

DO_MOUNT_CONTROL and DO_GIMBAL_MANAGER_PITCHYAW answer DENIED from any sender but the autopilot, and in both a pitch of -90 without a heading of its own is Point down. Any other command addressed to the gimbal device answers UNSUPPORTED. The gimbal device takes attitude setpoints only from the gimbal manager on the autopilot, component 1 of the vehicle's system, ignores a setpoint from another sender with a log line, and is pointed by a ground station through that manager.

An earth-frame hold (YAW_LOCK or YAW_IN_EARTH_FRAME) is the bridge's own heading hold. A pitch rate only gimbal (c01pro) takes pitch rates, NEUTRAL and pitch -90 only: a GIMBAL_DEVICE_SET_ATTITUDE angle is dropped, and a DO_MOUNT_CONTROL or DO_GIMBAL_MANAGER_PITCHYAW angle answers UNSUPPORTED with the log line `angle refused - pitch rate only on <model>`. The GDM relative move has no MAVLink form; it is reachable only through the ROS service `gimbal/move_relative`.

| GIMBAL_DEVICE_SET_ATTITUDE form | Bridge action |
|---|---|
| NEUTRAL flag | centre, on the rising edge of the flag only |
| RETRACT flag | refused with a log line |
| identity quaternion, NaN rates, any flags | centre, once per change |
| other finite quaternion, YAW_IN_VEHICLE_FRAME | vehicle-frame angle |
| other finite quaternion, YAW_LOCK or YAW_IN_EARTH_FRAME | earth heading hold at the quaternion yaw |
| pitch -90 quaternion, no turned yaw of its own | Point down, once per change; refused on the inverted mount |
| NaN quaternion, finite rates | rate command |
| NaN quaternion, all rates zero | stop and hold |

QGC centre and tilt-down arrive as these setpoints through the manager. Setpoints are ignored while the camera link is down, and on a pitch-only gimbal the yaw is dropped with a log line and the pitch applied. The latest command wins between a MAVLink setpoint, a ROS command and a web control, whether the vehicle is armed or not and also while a calibration, a self-test or a mount setup runs.

### Messages sent

The gimbal device component sends these messages.

| Message | Sent when | Content | QGC or PX4 use |
|---|---|---|---|
| HEARTBEAT | 1 Hz | MAV_TYPE_GIMBAL | PX4 telemetry_status |
| GIMBAL_DEVICE_INFORMATION | on request, and at the first autopilot heartbeat of a link | vendor, model, camera name, gimbal version or firmware, hardware, uid, capability flags, limits in radians (NaN for an absent axis) | PX4 makes the sender the setpoint target; QGC gimbal panel |
| GIMBAL_DEVICE_ATTITUDE_STATUS | 10 Hz, or the interval PX4 or QGC sets | quaternion, angular velocity, flags, failure flags, `delta_yaw` vehicle heading and its rate | PX4 gimbal_device_attitude_status; QGC gimbal indicator |
| STATUSTEXT | once at each onset of a gimbal fault | `<camera> gimbal <fault>`, severity WARNING | QGC message list |

| Capability flag | Set when |
|---|---|
| HAS_NEUTRAL | the profile lists PTZ |
| HAS_PITCH_AXIS | pitch axis |
| HAS_PITCH_LOCK | pitch axis on a gimbal that takes angles: an angle command or attitude feedback |
| HAS_ROLL_AXIS, HAS_ROLL_LOCK | roll axis and GAR in the profile `supports` list; no shipped profile |
| HAS_YAW_AXIS, HAS_YAW_FOLLOW | yaw axis; HAS_YAW_FOLLOW on a gimbal that takes angles |
| HAS_YAW_LOCK, SUPPORTS_YAW_IN_EARTH_FRAME | a steerable yaw axis |
| HAS_PITCH_FOLLOW, RETRACT, INFINITE_YAW, RC inputs | never |

GIMBAL_DEVICE_ATTITUDE_STATUS always carries ROLL_LOCK and PITCH_LOCK, and ACCEPTS_YAW_IN_EARTH_FRAME on a steerable yaw axis while the autopilot attitude is fresh. It reports YAW_LOCK and YAW_IN_EARTH_FRAME with the quaternion yaw in the earth frame (vehicle heading plus body yaw) while an earth hold, point tracking or an earth-frame setpoint runs with a fresh autopilot attitude, otherwise YAW_IN_VEHICLE_FRAME without YAW_LOCK. The limits are the ones the camera reports for its mount, else the profile's.

| Failure flag | Set when |
|---|---|
| AT_PITCH_LIMIT, AT_YAW_LIMIT, AT_ROLL_LIMIT | within 1 deg of a limit, or every present axis while the camera reports a limit warning |
| COMMS_ERROR | the camera link is down or the gimbal sends no attitude; the last attitude is sent at 1 Hz |
| NO_MANAGER | no manager setpoint for 5 s |
| MOTOR_ERROR | the gimbal is not holding, in protection or repeating its setup |
| CALIBRATION_RUNNING | a calibration, a self-test or a mount setup runs, until the attitude settles |
| SOFTWARE_ERROR | the gimbal is in its firmware boot mode |

The STATUSTEXT faults are `not holding`, `protection: motors off`, `repeating its setup`, `sends no attitude` and `in firmware boot mode`. The c01 sends the IET view angle as pitch with zero yaw and roll. The c01pro sends no attitude status.

## Vehicle state

The MAVLink branch reads these messages from the autopilot, component 1 of the vehicle's system, for the MAVLink setpoints, soft follow, geotags and field of view; the ROS branch reads the vehicle pose from TF.

| Message | Use |
|---|---|
| HEARTBEAT | vehicle system id; armed state for the disarmed-only services, the maintenance actions and a firmware flash; the active autopilot link an Apply confirmation names |
| ATTITUDE | vehicle attitude and rates |
| LOCAL_POSITION_NED | local position and velocity |
| GLOBAL_POSITION_INT | global position for geotags, CAMERA_IMAGE_CAPTURED and CAMERA_FOV_STATUS |
| HOME_POSITION | home altitude for the image centre of CAMERA_FOV_STATUS when the relative altitude is unknown |
