# Stamp of the attitude sample; frame_id is the camera's tf.parent_frame.
std_msgs/Header header
# deg roll, right side down positive.
float32 roll_deg
# deg from the horizon, down positive.
float32 pitch_deg
# deg from the nose, left positive.
float32 yaw_deg
# deg earth yaw of the optical axis, counterclockwise from the x axis of tf.world_frame; NaN when the vehicle yaw is stale.
float32 heading_deg
# deg/s pitch rate from successive samples, down positive.
float32 pitch_rate_dps
# deg/s yaw rate from successive samples, left positive.
float32 yaw_rate_dps
# Camera orientation in the vehicle body frame, REP 103 FLU.
geometry_msgs/Quaternion orientation_body
# Camera orientation in the world frame, REP 103 ENU; NaN components when unknown.
geometry_msgs/Quaternion orientation_world
# Pointing mode: native follow, vehicle angle, earth heading hold, host soft follow, gimbal/track point hold, camera image tracker, rate.
uint8 MODE_FOLLOW=0
uint8 MODE_ANGLE=1
uint8 MODE_HEADING_HOLD=2
uint8 MODE_SOFT_FOLLOW=3
uint8 MODE_TRACK=4
uint8 MODE_IMAGE_TRACKING=6
uint8 MODE_RATE=7
# Active pointing mode, one of MODE_*.
uint8 mode
# True while pitch is at a mechanical limit.
bool at_limit_pitch
# True while yaw is at a mechanical limit.
bool at_limit_yaw
# s since the last gimbal attitude frame.
float32 attitude_age_s
# s since the last vehicle attitude sample.
float32 vehicle_state_age_s
# Gimbal condition: unknown, holding, not holding, motion blocked, repeating its setup, no attitude, settling after a mount change or calibration step, calibrating, self test, at a limit, boot mode.
uint8 CONDITION_UNKNOWN=0
uint8 CONDITION_HOLDING=1
uint8 CONDITION_NOT_HOLDING=2
uint8 CONDITION_PROTECTION=3
uint8 CONDITION_REPEATING_SETUP=4
uint8 CONDITION_NO_ATTITUDE=5
uint8 CONDITION_SETTLING=6
uint8 CONDITION_CALIBRATING=7
uint8 CONDITION_SELF_TEST=8
uint8 CONDITION_LIMIT_WARNING=9
uint8 CONDITION_BOOT_MODE=10
# Gimbal condition, one of CONDITION_*.
uint8 condition
# True when the camera reports the condition; false when the bridge derives it from the attitude.
bool condition_reported
