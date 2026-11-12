# Part the status is for, one of FirmwareImage KIND_*.
uint8 kind
# Version the camera or gimbal reports; empty when unread.
string installed
# Vendor index entry matching the model and hardware revision; empty when none matches.
FirmwareImage[<=1] entry
# Images stored on the host for this part, the package recovery images included.
FirmwareImage[] stored
# True when the matching entry is newer than the installed version.
bool update_offered
# Latest image on the vendor server; empty until a check with check_server.
FirmwareImage[<=1] latest
# Server check result: empty when unchecked or answered, else the condition and the way out.
string server_message
