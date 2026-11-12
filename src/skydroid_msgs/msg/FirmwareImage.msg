# Image name as the vendor index lists it, for example C12Camera.
string name
# Image kind: camera or gimbal.
uint8 KIND_CAMERA=0
uint8 KIND_GIMBAL=1
# Kind of the image, one of KIND_*.
uint8 kind
# Image version as the vendor index lists it.
string version
# Host path of the stored image; empty when it is only on the server.
string file
# Download URL on the vendor server.
string url
# Bytes of the image.
uint64 size_bytes
# SHA-256 of the image, lowercase hex.
string sha256
# Last-Modified of the image on the vendor server; empty when unknown.
string last_modified
