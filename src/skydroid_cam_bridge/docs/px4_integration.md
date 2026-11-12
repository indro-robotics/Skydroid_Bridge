# PX4 integration

This document gives the setup steps, FMU parameters, message flow and mavlink-router block that make PX4 the gimbal manager and camera trigger for the camera linked to MAVLink, a C12 in the examples (camera 1/100, gimbal 1/154). It applies to PX4 1.13 or later over MAVLink 2; the full version table is in [mavlink_interface.md](mavlink_interface.md#compatibility).

## Setup

Setup takes five steps on a disarmed vehicle with mavlink-router running and the camera answering in the web UI. The FMU parameters are set from QGC (Vehicle Setup, Parameters) or the MAVLink console.

1. On the Node tab, switch MAVLink service on, select the camera in the Camera list of the MAVLink section and press Apply; the camera restarts. The bridge writes the camera's [router block](#mavlink-router-block), restarts mavlink-router and shows the camera's Listening port, Camera component id and Gimbal component id, which set the port and ids. The list is greyed out while no mavlink-router runs.
2. Set these four parameters on the FMU.

   | Parameter | PX4 default | Set to |
   |---|---|---|
   | `MNT_MODE_IN` | -1 (disabled) | 4 |
   | `MNT_MODE_OUT` | 0 (AUX) | 2 |
   | `TRIG_INTERFACE` | 4 (generic PWM) | 3 |
   | `TRIG_MODE` | 0 (disabled) | 4 |

3. Reboot the FMU. `TRIG_INTERVAL` and `TRIG_MIN_INTERVA` appear after this reboot.
4. Set these two parameters on the FMU.

   | Parameter | PX4 default | Set to |
   |---|---|---|
   | `TRIG_INTERVAL` | 40 | 1000 |
   | `TRIG_MIN_INTERVA` | 1 | 500 |

5. Run the [link check](#link-check).

Leave the four trigger parameters unchanged on a vehicle whose trigger output drives another camera.

> With MAVLink service on, the linked camera's firmware flash is refused while the vehicle is armed and until the autopilot heartbeat reaches the bridge through the router block. A camera not linked to MAVLink flashes without it.

## FMU parameters

The table gives every FMU parameter the bridge depends on and its effect.

| Parameter | Value | Effect |
|---|---|---|
| `MNT_MODE_IN` | 4 | starts the gimbal module; accepts gimbal v2, DO_MOUNT_CONTROL and ROI (reboot) |
| `MNT_MODE_OUT` | 2 | drives the gimbal with GIMBAL_DEVICE_SET_ATTITUDE (reboot) |
| `MNT_MAV_SYSID` | 1 (default) | gimbal v1 output only, unused with `MNT_MODE_OUT` 2 |
| `MNT_MAV_COMPID` | 154 (default) | gimbal v1 output only; v2 targets the GIMBAL_DEVICE_INFORMATION sender |
| `MNT_DO_STAB` | 0 (default) | the C12 stabilizes itself |
| `TRIG_INTERFACE` | 3 | trigger events leave as MAVLink camera commands (reboot) |
| `TRIG_MODE` | 4 | starts camera_trigger; survey photos by distance, single shots on command (reboot) |
| `TRIG_INTERVAL` | 1000 | ms between shots in interval capture |
| `TRIG_MIN_INTERVA` | 500 | ms; a single shot sooner than this is rejected |
| `USB_MAV_MODE` | 2 (default) | onboard mode on the USB link that mavlink-router opens |
| `MAV_SYS_ID` | 1 (default) | the bridge takes the vehicle system id from the autopilot heartbeat |

## FMU to bridge

These messages leave the FMU USB link in onboard mode.

| Message | Target | Rate | Content |
|---|---|---|---|
| GIMBAL_DEVICE_SET_ATTITUDE | 1/154 (0 before discovery) | 5 Hz, repeated | quaternion, angular velocity, ROLL/PITCH/YAW_LOCK flags |
| COMMAND_LONG REQUEST_MESSAGE 283 | 0/0 | 1 Hz until answered | requests GIMBAL_DEVICE_INFORMATION |
| COMMAND_LONG IMAGE_START_CAPTURE | 1/100 to 1/105 | per trigger, retried until ACK | param3 1, param4 sequence |
| COMMAND_LONG DO_DIGICAM_CONTROL | 1/100 to 1/105 | per trigger, once | param5 1 |
| CAMERA_TRIGGER | broadcast | per trigger | time_usec, seq |
| ATTITUDE | broadcast | up to 100 Hz | vehicle attitude for the earth-frame yaw, geotags and field of view |
| AUTOPILOT_STATE_FOR_GIMBAL_DEVICE | none | gimbal mode links only | never sent on this link |

## Bridge to FMU

These messages leave the bridge toward the FMU.

| Message | From | PX4 use |
|---|---|---|
| HEARTBEAT MAV_TYPE_CAMERA | 1/100 | camera_status: active camera system for DO_DIGICAM_CONTROL |
| HEARTBEAT MAV_TYPE_GIMBAL | 1/154 | gimbal heartbeat in telemetry_status |
| GIMBAL_DEVICE_INFORMATION | 1/154 | sender compid becomes the GIMBAL_DEVICE_SET_ATTITUDE target |
| GIMBAL_DEVICE_ATTITUDE_STATUS, target 0/0 | 1/154 | gimbal_device_attitude_status topic, forwarded to the other links |
| COMMAND_ACK | 1/100, 1/154 | ends the IMAGE_START_CAPTURE retries |

## Commanding the gimbal and camera

PX4 at 1/1 is the gimbal manager and controls region of interest and mission pointing. Commands go to it, and the device receives only GIMBAL_DEVICE_SET_ATTITUDE. ROS gimbal commands never pass through PX4: the bridge drives the camera with them directly, and the latest command from any source wins.

| Command to 1/1 | PX4 handling | Reaches the device |
|---|---|---|
| DO_GIMBAL_MANAGER_CONFIGURE | sets primary control (param1 sysid, param2 compid; -2 self, -3 release) | nothing |
| DO_GIMBAL_MANAGER_PITCHYAW | DENIED unless the sender holds primary control | quaternion from param1 pitch, param2 yaw; rates param3, param4; flags param5 |
| GIMBAL_MANAGER_SET_ATTITUDE, GIMBAL_MANAGER_SET_MANUAL_CONTROL | ignored unless the sender holds primary control | quaternion and rates |
| DO_MOUNT_CONTROL, param7 2 | sender takes primary control | param1 pitch absolute, param3 yaw body frame (no YAW_LOCK) |
| DO_MOUNT_CONTROL, param7 0 or 1 | neutral | NEUTRAL attitude |
| DO_SET_ROI_LOCATION, DO_SET_ROI_WPNEXT_OFFSET | points at a location | angles only with a valid global position |
| DO_SET_ROI_NONE | neutral, PX4 takes primary control | identity quaternion with NaN rates and the previous flags; the camera centres |

A pitch -90 setpoint without a yaw of its own is Point down. On the inverted mount the bridge refuses it and logs `point down refused - mount inverted. Use Center gimbal or Point to angle.`; a DO_MOUNT_CONTROL or DO_GIMBAL_MANAGER_PITCHYAW addressed to 1/154 answers DENIED.

Camera commands either reach the camera component directly or pass through camera_trigger.

| Source | Path | Reaches the camera |
|---|---|---|
| QGC camera controls | mavlink-router directly to the camera's component id | the command itself |
| Mission IMAGE_START_CAPTURE, single shot | navigator converts it into DO_DIGICAM_CONTROL, camera_trigger fires | DO_DIGICAM_CONTROL, then IMAGE_START_CAPTURE with the sequence 15 ms later; one photo |
| Mission IMAGE_START_CAPTURE, count 0 or above 1 | forwarded to the camera id the item names, else 1/100 | IMAGE_START_CAPTURE with interval and count |
| Mission IMAGE_STOP_CAPTURE, SET_CAMERA_MODE | forwarded to the camera id the item names, else 1/100 | the command itself |
| Mission VIDEO_START_CAPTURE, VIDEO_STOP_CAPTURE | forwarded to 1/100 | the command itself |
| DO_DIGICAM_CONTROL to 1/1 | camera_trigger fires once | IMAGE_START_CAPTURE, DO_DIGICAM_CONTROL |
| DO_SET_CAM_TRIGG_DIST, DO_TRIGGER_CONTROL | camera_trigger fires each time the vehicle covers the set distance | one IMAGE_START_CAPTURE per shot |

A command addressed to 1/100 gets its COMMAND_ACK from 1/100 only; PX4 at 1/1 sends none for it.

## Bridge requirements

The PX4 paths above depend on three conditions.

- The bridge sends GIMBAL_DEVICE_INFORMATION from the gimbal device only, on request and at the first autopilot heartbeat of each link: PX4 aims its setpoints at the last sender, so a Gimbal component id change reaches PX4 without a reboot.
- PX4 missions send video start and stop to 1/100 only, and photo series, image stop and camera mode items to 1/100 unless the item names a camera, which no QGC plan does: with another Camera component id these items never reach the camera. QGC controls, mission single shots and distance triggers reach the camera at every id from 100 to 105.
- Mission single shots need camera_trigger running (`TRIG_MODE` 4): without it the camera receives DO_DIGICAM_CONTROL alone.

[mavlink_interface.md](mavlink_interface.md#addressing) gives the components and commands the bridge acts on.

## Survey distance triggering

A QGC survey or corridor scan plans its photos by distance with DO_SET_CAM_TRIGG_DIST. With `TRIG_MODE` 3 or 4, camera_trigger fires by distance.

> With `TRIG_MODE` 1 a survey takes photos every `TRIG_INTERVAL`, not by distance.

## Earth-frame yaw

The camera has no earth frame; the bridge holds an earth heading on the host from the FMU ATTITUDE and never commands the vehicle.

| Item | Behaviour |
|---|---|
| GIMBAL_DEVICE_SET_ATTITUDE with YAW_LOCK or YAW_IN_EARTH_FRAME | the bridge holds the quaternion yaw as a compass heading while the vehicle turns |
| GIMBAL_DEVICE_SET_ATTITUDE with YAW_IN_VEHICLE_FRAME | yaw from the nose; the camera follows the vehicle |
| QGC yaw lock, DO_SET_ROI_LOCATION | arrive as YAW_LOCK setpoints from the gimbal manager |
| GIMBAL_DEVICE_ATTITUDE_STATUS during an earth hold or point tracking | YAW_LOCK and YAW_IN_EARTH_FRAME, quaternion yaw in the earth frame |
| GIMBAL_DEVICE_ATTITUDE_STATUS otherwise | YAW_IN_VEHICLE_FRAME, no YAW_LOCK |
| `delta_yaw` | the vehicle heading |
| stale ATTITUDE (older than 0.3 s) | the gimbal stops once; the earth flags clear |

A photo taken during an earth hold is geotagged by PX4 with an absolute heading.

> PX4 may yaw the vehicle toward a ROI in an auto mode. The bridge sends no ROI command; a ROI comes only from QGC or a mission.

## Pitch-only gimbal device (C01, C01 Pro)

A C01 or C01 Pro is a pitch-only gimbal device. The FMU parameters above are unchanged; the FMU has no yaw control of the device.

| Item | C01 | C01 Pro |
|---|---|---|
| GIMBAL_DEVICE_INFORMATION | HAS_PITCH_AXIS, HAS_PITCH_LOCK, HAS_NEUTRAL | HAS_PITCH_AXIS, HAS_NEUTRAL |
| GIMBAL_DEVICE_SET_ATTITUDE angle | pitch applied, yaw ignored | dropped with `pitch rate only` |
| GIMBAL_DEVICE_SET_ATTITUDE rate | pitch rate applied | pitch rate applied |
| DO_MOUNT_CONTROL, DO_GIMBAL_MANAGER_PITCHYAW | pitch applied, yaw ignored | angle refused, pitch rate applied |
| pitch -90, NEUTRAL | Point down, centre | Point down, centre |
| DO_SET_ROI_* | pitch toward the location only | no effect |
| GIMBAL_DEVICE_ATTITUDE_STATUS | pitch from the camera view angle, yaw and roll zero | none; the camera reports no attitude |
| IMAGE_START_CAPTURE, VIDEO_START_CAPTURE | System storage only | System storage only |

Yaw and roll limits read NaN on both. On a C01 Pro `gimbal test pitch -90` is the gimbal check of the link check: an angle such as `gimbal test pitch -45` logs `angle refused - pitch rate only on C01PRO`.

## MAVLink router block

Linking a camera writes one block into the file of the running mavlink-router, named `skydroid_<camera-ip>_<port>` after the camera's address and control port. The bridge listens on 127.0.0.1 at the block's port, the camera's Listening port, and PX4 addresses the camera and its gimbal through it at the Camera component id and Gimbal component id, 1/100 and 1/154 by default. A port another endpoint of the file holds takes the next free one from 14580. Every other line of the file is unchanged.

The block of a C12 at 192.168.144.108 with control port 5000:

```
[UdpEndpoint skydroid_192.168.144.108_5000]
# managed by skydroid_bridge
Mode = Normal
Address = 127.0.0.1
Port = 14580
AllowMsgIdOut = 0,30,32,33,75,76,242,281,284,320,321,323
```

The `AllowMsgIdOut` line is the block's message filter: mavlink-router v4 or later passes the bridge only the messages it reads.

With Manage router file off on the Node tab, the bridge writes no block and never restarts mavlink-router, and the block already in the file stays as it is and still carries the link.

A router file managed by hand carries one block like the one above for the linked camera, with `Port` set to the Listening port the Node tab shows: the bridge's own block, or a block under a name without the `skydroid_` prefix written in its place, with the bridge's block deleted in the same edit; restart mavlink-router after the edit.

Delete a block written by hand for the camera before switching Manage router file back on: it keeps its port, the camera's block takes the next free one, and the block written by hand then sends to a port nothing listens on.

The uninstall leaves the router file unchanged while Manage router file is off; `./uninstall.sh --remove-router-endpoints` removes the bridge's blocks and restarts mavlink-router once.

The MAVLink router section of the Node tab shows the file in an editor. Save and restart router writes the edited file, keeps the previous one as a backup and restarts mavlink-router. Restore router file unlinks the camera, restores the file to its state before the bridge first changed it and restarts mavlink-router and the camera.

> Each mavlink-router restart drops the ground station link for about 2 s.

A hand-written `skydroid_` block keeps its port, the camera's block takes the next free one, and the core log names the hand-written block as not managed by the bridge. To give the port back to the camera, delete the hand-written block in the editor, press Save and restart router, then set Listening port to that port.

## Link check

The link check consists of the router checks on the host, the PX4 commands in the QGC MAVLink console and the QGC checks, all made while the bridge runs.

| Step | Pass condition |
|---|---|
| the mavlink-router log | endpoint skydroid_192.168.144.108_5000 listed on 127.0.0.1:14580 |
| `ss -ulpn \| grep 14580` | the MAVLink adapter (python3) bound to 127.0.0.1:14580 while it runs |
| `param show MNT_MODE_*` and `param show TRIG_*` | values match the setup steps |
| `gimbal status` | output MAVLink gimbal protocol v2, gimbal device compid found: 154 |
| `listener gimbal_device_information` | vendor and model of the C12 |
| `listener gimbal_device_attitude_status` | updates while the bridge runs |
| `gimbal test pitch -45` on a hanging camera, `gimbal test pitch 20` on an inverted one; then `gimbal test pitch 0` | camera pitch follows; `gimbal test pitch 0` levels it |
| QGC photo button, or DO_DIGICAM_CONTROL with param5 1 to 1/1 | one photo per command in System storage; `camera_trigger test` triggers no camera on the MAVLink interface |
| QGC MAVLink Inspector | HEARTBEAT from 1/100 and 1/154; GIMBAL_MANAGER_STATUS from 1/1 with gimbal_device_id 154 |
| QGC camera page | C12 listed with its video stream; photo and video buttons reach the camera |
| QGC gimbal control | control acquired, primary_control_sysid 255; pitch and yaw follow the controls |
