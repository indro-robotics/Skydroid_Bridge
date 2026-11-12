# Frame of yaw_deg: VEHICLE yaw from the nose, EARTH yaw in tf.world_frame held as the vehicle turns.
uint8 FRAME_VEHICLE=0
uint8 FRAME_EARTH=1
# Yaw frame, one of FRAME_*.
uint8 frame
# deg; VEHICLE: from the nose, left positive; EARTH: counterclockwise from the x axis of tf.world_frame; NaN leaves the axis.
float32 yaw_deg
# deg from the horizon, down positive; NaN leaves the axis.
float32 pitch_deg
# deg/s slew toward the target; NaN or 0 uses the camera's angle speed.
float32 slew_dps
