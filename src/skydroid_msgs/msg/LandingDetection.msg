# Stamp of the AI result; frame_id names the optical frame of the main stream.
std_msgs/Header header
# Areas the camera recognized, 1 to 8, one per set bit of its area mask from the lowest; empty when none.
uint8[] areas
# Target centre x, normalized 0..1 from the left edge; NaN when the camera reports no centre.
float32 x
# Target centre y, normalized 0..1 from the top edge; NaN when the camera reports no centre.
float32 y
# deg offset angle A as the camera reports it, 0..360; NaN when it reports none.
float32 offset_a_deg
# deg offset angle B as the camera reports it, 0..360; NaN when it reports none.
float32 offset_b_deg
# deg offset angle C as the camera reports it, 0..360; NaN when it reports none.
float32 offset_c_deg
# deg offset angle D as the camera reports it, 0..360; NaN when it reports none.
float32 offset_d_deg
