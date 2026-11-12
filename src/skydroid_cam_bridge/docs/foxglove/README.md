# Foxglove layout

The layout `skydroid_bridge.json` shows one camera, `front`, in Foxglove Studio: the visible stream, gimbal and pointing plots, camera and track status, the `status` diagnostics, service buttons and `gimbal/rate_cmd` buttons.

## Import

Foxglove connects to the host through foxglove_bridge on port 8765. Start it in a shell that has sourced the skydroid_bridge workspace; without it the gimbal plots, the status panels and the palette button stay empty.

```bash
source <workspace>/install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

In Foxglove, open a connection to `ws://<host-address>:8765`, then choose Layouts, Import from file, and select `skydroid_bridge.json`. The image panel shows `visible/image_raw/compressed` and stays blank while the stream's Compressed images is off; Foxglove compressed video, off by default, adds the camera's encoded video on `visible/packets` for a video panel.

A rate button moves the gimbal for `gimbal.rate_cmd_timeout_s` (0.5 s) per press. The palette button sends code 4 (ironbow), one of the `SetPalette` constants.

## Another camera

The command below writes a copy of the layout for the camera `<camera>`; import the copy the same way.

```bash
sed 's#/skydroid/front/#/skydroid/<camera>/#g' skydroid_bridge.json > skydroid_<camera>.json
```

Some buttons do nothing on a profile that lacks the function; the refusal appears in the node log.

| Button | Refused on |
|---|---|
| yaw left, yaw right | c01, c01pro |
| capture, record start, record stop | a camera with neither capture target ticked; c01, c01pro, generic and c20 save to System storage only |
| palette ironbow | a camera without a thermal stream: every profile except c12, c12ai, c13, c14 and c14pro, and a C14LITE |
