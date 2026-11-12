# Camera definitions

This directory contains one MAVLink camera definition per profile and one per further model string a profile serves (`<profile>_<model>.xml`), the file QGC loads to build its camera settings panel.

[docs/mavlink_interface.md](../../docs/mavlink_interface.md#camera-definition) describes how the bridge serves a definition and when QGC loads it again. This command rewrites the files of this directory from the profiles after a profile edit.

```bash
ros2 run skydroid_cam_bridge camera_definition
```

An enum option value is the position of the choice in the profile `values` list; a switch is 0 off, 1 on; an integer setting with listed values offers those values, each its own option value. Every parameter is writable. Each description and option name is the label the camera page shows.

| Parameter | Setting key |
|---|---|
| `CAM_MODE` | none |
| `CAM_PALETTE` | `palette` |
| `CAM_VID_KBPS` | `video.bitrate_kbps` |
| `CAM_VID_FLIPH`, `CAM_VID_FLIPV` | `video.flip_h`, `video.flip_v` |
| `CAM_STRM_RES`, `CAM_STRM_ENC` | `stream.resolution`, `stream.encoding` |
| `CAM_OSD`, `CAM_LED` | `osd`, `led` |
| `CAM_IMG_HDR` | `image.hdr` |
| `CAM_AI_LANDING` | `ai.landing` |
| `CAM_IMG_STYLE` | `image.style` |
| `CAM_THERM_SHUT` | `thermal.auto_shutter_s` |
| `CAM_THERM_SCENE` | `thermal.scene` |
| `CAM_ZOOM_LENS` | none |

`CAM_MODE` selects photo, video or survey mode, is hidden in the panel, and hides the record resolution in photo and survey mode. `CAM_ZOOM_LENS` selects the wide or telephoto lens on every model whose profile sets `lens_switch`. A model with mount modes offers no `CAM_VID_FLIPH` or `CAM_VID_FLIPV`: each mount change sets both flips.
