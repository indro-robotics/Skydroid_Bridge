# Stamp of the status; frame_id names the tracked stream.
std_msgs/Header header
# Tracker state: idle, commanded without feedback, tracking, target lost.
uint8 STATE_IDLE=0
uint8 STATE_COMMANDED=1
uint8 STATE_TRACKING=2
uint8 STATE_LOST=3
# Tracker state, one of STATE_*.
uint8 state
# Tracking request kind: point, rectangle or AI target index.
uint8 MODE_POINT=0
uint8 MODE_RECTANGLE=1
uint8 MODE_INDEX=2
# Request kind, one of MODE_*.
uint8 mode
# Target centre x, normalized 0..1 from the left edge.
float32 x
# Target centre y, normalized 0..1 from the top edge.
float32 y
# Box left edge, normalized 0..1; NaN unknown.
float32 x0
# Box top edge, normalized 0..1; NaN unknown.
float32 y0
# Box right edge, normalized 0..1; NaN unknown.
float32 x1
# Box bottom edge, normalized 0..1; NaN unknown.
float32 y1
# Tracker confidence 0..1; NaN on the TOP channel.
float32 confidence
# deg target yaw offset from the optical axis, left positive.
float32 offset_yaw_deg
# deg target pitch offset from the optical axis, down positive.
float32 offset_pitch_deg
# True when the camera reports tracking results; false on the TOP channel.
bool feedback_available
# Channel of the status: top or ai.
string source
