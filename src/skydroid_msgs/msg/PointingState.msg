# Stamp of the loop tick; frame_id is the camera's tf.parent_frame.
std_msgs/Header header
# Active pointing mode, one of GimbalState MODE_*.
uint8 mode
# Setpoint origin: ros or mavlink.
string source
# Loop in use: rate or angle.
string loop
# deg yaw target from the nose, left positive.
float32 target_yaw_deg
# deg pitch target from the horizon, down positive.
float32 target_pitch_deg
# deg yaw target minus measured yaw, wrapped to -180..180.
float32 error_yaw_deg
# deg pitch target minus measured pitch.
float32 error_pitch_deg
# deg earth yaw to the gimbal/track point, counterclockwise from the x axis of tf.world_frame; NaN outside the point hold or before its point resolves.
float32 target_bearing_deg
# m range to the gimbal/track point; NaN outside the point hold or before its point resolves.
float32 target_distance_m
# True while the yaw target lies past the yaw limit.
bool yaw_saturated
# True while the pitch target lies past the pitch limit.
bool pitch_saturated
# True while the vehicle attitude of the command source is older than its limit: tf.max_age_s on ROS.
bool attitude_stale
# True while the vehicle position of the command source is older than its limit: tf.max_age_s on ROS.
bool position_stale
# True while the gimbal attitude stream is stale.
bool gimbal_stale
