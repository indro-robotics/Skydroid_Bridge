# Stamp of the zoom reading.
std_msgs/Header header
# Zoom step, 0 at the widest.
int32 step
# Largest zoom step of the model.
int32 step_max
# Magnification factor from the model formula; NaN when unknown.
float32 factor
# Active lens: wide or telephoto.
uint8 LENS_WIDE=0
uint8 LENS_TELE=1
# Lens in use, one of LENS_*.
uint8 lens
# Zoom kind of the model: none, digital steps on one lens, optical lens zoom, digital steps across two lenses.
uint8 KIND_NONE=0
uint8 KIND_DIGITAL=1
uint8 KIND_OPTICAL=2
uint8 KIND_HYBRID=3
# Zoom kind of the model, one of KIND_*.
uint8 kind
# deg horizontal field of view at the current zoom.
float32 hfov_deg
# deg vertical field of view at the current zoom.
float32 vfov_deg
