# skydroid_msgs

This package contains the messages, services and actions of the Skydroid camera bridge. Angles are float32 degrees and rates degrees per second, signed as REP 103: roll right side down positive, pitch down positive from the horizon, yaw left positive from the nose. An earth yaw is counterclockwise from the x axis of the bridge's TF world frame, which points east where that frame is east-north-up. Enumerations are uint8 constants in the type that uses them.

Each file under `msg/`, `srv/` and `action/` gives the unit and frame of every field; a header `frame_id` names a TF frame of the camera, the gimbal parent frame or the TF world frame.

The install makes the package available in every ROS shell on the host. A ROS program on another machine builds this package from the same revision of the repository and sources its install.

```
colcon build --packages-select skydroid_msgs
source install/setup.bash
```

## Messages

The bridge topics and service fields use these messages.

| Type | Content |
|---|---|
| `GimbalAngleCmd` | Angle target in the vehicle or earth frame, with slew rate |
| `GimbalState` | Gimbal attitude, heading, rates, orientations, pointing mode, limits, condition, data age |
| `GimbalInfo` | Model, axes, limits, rate unit, install angle, mounts and capability flags |
| `PointingState` | Host pointing mode, source, target, error, target bearing and distance, saturation and staleness |
| `CameraStatus` | Link, identity, address, stream URLs, recording targets, SD card, capture counters, exposure time and last error |
| `CameraStream` | One stream: name, relay RTSP URL and camera RTSP URL |
| `RecordingState` | Card and host recording state, host files, refusal, media folder use against the cap |
| `SettingValue` | One setting: key, value, allowed values, unit, label, lens |
| `CameraSettings` | Readback of every setting |
| `ZoomState` | Zoom kind, step, factor, lens and field of view |
| `ImageCaptured` | Photo index, card and host result, host files, geotag, orientation at capture |
| `TrackStatus` | Tracker state, target box, offsets and the reporting channel |
| `TrackTarget` | One AI-recognized target: index, class, normalized box, confidence |
| `TrackTargets` | Every AI-recognized target of one frame |
| `LandingDetection` | Precise landing result: recognized areas, target centre, offset angles |
| `MediaFile` | One album file: storage, stream, kind, time, size, duration, resolution |
| `MediaResult` | Result of a fetch or delete for one album file |
| `FirmwareImage` | One firmware image: name, kind, version, file, URL, size, SHA-256 |
| `FirmwareStatus` | Installed version, matching index entry, stored images, update offered, server latest and check result |

## Services

The bridge serves these services.

| Type | Content |
|---|---|
| `SetGimbalAngle` | Angle command with the clamped result |
| `MoveGimbalRelative` | Yaw and pitch change from the current angle, with speed |
| `SetZoom` | Zoom to a preset, step, factor, percent or lens |
| `SetPalette` | Thermal palette |
| `GetSetting` | Read one camera setting back from the camera |
| `SetSetting` | Write one camera setting |
| `SetSettings` | Write several camera settings |
| `ListSettings` | Every camera setting with allowed values, read again from the camera on request |
| `Capture` | Single, burst or interval photo capture to the camera's capture targets |
| `CaptureTo` | One photo on the card, the host or both, with the result per target |
| `RecordTo` | Start or stop recording on the card, the host or both, with the state per target |
| `GimbalCalibrate` | Full, horizontal or vertical gimbal calibration |
| `GimbalTrim` | Trim steps on one axis, or clear trim |
| `SetMount` | Standard, inverted or nose mount, with the install angle for nose |
| `TrackStart` | Point, rectangle or AI target index tracking on the visible or thermal stream |
| `MeasureRange` | One laser range with the target point |
| `GetSystemInfo` | Model, firmware, hardware, gimbal version, UID, IP and gateway |
| `SetNetwork` | Camera address change, verified at the new address: IP, gateway, DNS and backup DNS, with confirm |
| `ListMedia` | Album files of the host or the camera card, filtered by stream and kind, with a rescan and the card access state |
| `FetchMedia` | Copy camera card files to the host |
| `DeleteMedia` | Delete album files, refused unless `confirm` is true |
| `GetFirmwareStatus` | Camera and gimbal firmware status, with an optional server check |

## Actions

The bridge serves these actions.

| Type | Content |
|---|---|
| `PointGimbal` | Move to an angle and report arrival within a tolerance |
| `PushFirmware` | Push a stored, server or host firmware image with progress, refused unless `confirm` is true |
