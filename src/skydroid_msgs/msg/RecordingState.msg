# Target state: off, on, refused, absent where the camera cannot record on the target.
uint8 STATE_OFF=0
uint8 STATE_ON=1
uint8 STATE_REFUSED=2
uint8 STATE_ABSENT=3
# Recording on the camera card, one of STATE_*.
uint8 card
# Recording on the host, one of STATE_*.
uint8 host
# Host recording files in progress or last written, one per stream, in the camera's videos folder; empty when none.
string[] host_files
# Refusal condition and the way out of each refused target; empty when none.
string refusal
# MB used in the media folder.
float32 host_dir_used_mb
# MB size cap of the media folder; 0 when off.
float32 host_dir_max_mb
