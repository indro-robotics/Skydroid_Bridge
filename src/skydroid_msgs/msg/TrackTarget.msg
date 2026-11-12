# Target number the AI assigns, wraps after 65535.
uint16 index
# Recognition label (AI type 0..3: multi_rotor_drone, fixed_wing_drone, person, car); an unlisted type as its code in text.
string class_name
# Box left edge, normalized 0..1 from the left.
float32 x0
# Box top edge, normalized 0..1 from the top.
float32 y0
# Box right edge, normalized 0..1 from the left.
float32 x1
# Box bottom edge, normalized 0..1 from the top.
float32 y1
# Recognition confidence 0..1; NaN unknown.
float32 confidence
