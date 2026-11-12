# Album key of the file; a card file and its host copy share the key.
string name
# File name on the storage.
string file
# Folder of the file on the camera card; empty for host files.
string folder
# Stream the file contains, from its name; card for a card file or card copy whose name names no lens.
string stream
# Storage: host files of the camera, or the camera card.
uint8 STORAGE_SYSTEM=0
uint8 STORAGE_CAMERA=1
# Storage of the file, one of STORAGE_*.
uint8 storage
# File kind: video or photo.
uint8 KIND_VIDEO=1
uint8 KIND_PHOTO=2
# Kind of the file, one of KIND_*.
uint8 kind
# Host files: the file modification time; card files: the server listing time.
builtin_interfaces/Time stamp
# Bytes on the storage.
uint64 size_bytes
# s video length; NaN for a photo or when unknown.
float32 duration_s
# px image width; 0 when unknown.
uint32 width
# px image height; 0 when unknown.
uint32 height
