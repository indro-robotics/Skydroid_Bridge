# Camera model as reported by MOD, for example C12.
string model
# True when the gimbal has a pitch axis.
bool has_pitch
# True when the gimbal has a yaw axis.
bool has_yaw
# deg lower pitch limit, from the horizon, down positive.
float32 pitch_min_deg
# deg upper pitch limit, from the horizon, down positive.
float32 pitch_max_deg
# deg lower yaw limit, from the nose, left positive.
float32 yaw_min_deg
# deg upper yaw limit, from the nose, left positive.
float32 yaw_max_deg
# deg/s largest rate the gimbal accepts.
float32 max_rate_dps
# deg/s per rate command count of the firmware.
float32 rate_unit_dps
# deg camera install angle as read back by AI 9/2; NaN without the AI channel.
float32 install_angle_deg
# Mount, the SetMount constants: standard hanging install, inverted on top, nose install.
uint8 MOUNT_STANDARD=0
uint8 MOUNT_INVERTED=1
uint8 MOUNT_NOSE=2
# Mounts the model accepts, each one of MOUNT_*; empty when the mount is fixed.
uint8[] mount_modes
# Mount in effect, one of MOUNT_*.
uint8 mount
# TOP tags the profile lists for this model.
string[] supports
# True when absolute angle commands are supported.
bool can_angle
# True when earth-frame yaw hold is available.
bool can_earth_yaw
# True when the gimbal/track point hold is available.
bool can_track
# True when the camera image tracker takes a point.
bool can_track_point
# True when the camera image tracker takes a rectangle.
bool can_track_rect
# True when the camera carries a laser rangefinder.
bool has_rangefinder
# True when the camera carries a thermal lens.
bool has_thermal
# True when the camera zooms.
bool has_zoom
# True when the gimbal streams its attitude.
bool has_attitude_feedback
