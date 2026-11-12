# Stamp of the capture command.
std_msgs/Header header
# Photo index since the bridge started.
uint32 index
# True when every requested target took the photo.
bool success
# Target state: off, on, refused, absent where the model has no such target.
uint8 STATE_OFF=0
uint8 STATE_ON=1
uint8 STATE_REFUSED=2
uint8 STATE_ABSENT=3
# Photo on the camera card, one of STATE_*.
uint8 card
# Photo on the host, one of STATE_*.
uint8 host
# Host photos, one per captured stream, in the camera's pictures folder of the media folder; empty unless host is STATE_ON.
string[] host_files
# True when the camera tagged the card photo with the vehicle position stored in the bridge.
bool geotagged
# Camera orientation in the world frame, REP 103 ENU; NaN components when unknown.
geometry_msgs/Quaternion orientation_world
# deg gimbal pitch from the horizon, down positive.
float32 gimbal_pitch_deg
# deg gimbal yaw from the nose, left positive.
float32 gimbal_yaw_deg
# deg earth yaw of the optical axis, counterclockwise from the x axis of tf.world_frame; NaN unknown.
float32 heading_deg
