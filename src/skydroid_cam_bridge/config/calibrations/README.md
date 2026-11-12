# Camera calibrations

This folder contains the camera_info calibration files shipped with the package, one YAML file per camera stream, named `<camera>_<stream>.yaml`.

- A stream uses a file when the `video.streams.<stream>.calibration` key of its camera file names it; without one the stream publishes a pinhole model from the profile field of view.
- A calibration applies to the main stream at zoom step 0 only, and to no stream of a C01 or C01 Pro.
- A file dropped on the configuration page, or solved there from captured frames, is stored in `calibrations/` of the settings folder `~/.config/skydroid_bridge`, which is searched before this folder; a file whose image size differs from the stream's is refused.
- A calibration made for another camera does not apply.

A file can carry the entry `image_orientation` (`quarter_turns` 0 to 3 and `mirror`), the image orientation it was taken in. When the stream flips differ from it, as after a mount change, the stream publishes the intrinsics turned or mirrored to match; a file without the entry counts as taken in the camera's native orientation.
