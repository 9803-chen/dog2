# A same-session, static geometric hypothesis. No motion/clearance authority.
std_msgs/Header header
string session_id
uint64 map_epoch
uint64 capture_ns
bool active
float64[3] center
float64[3] normal
float64[3] base_xyz
float64 offset_d_m
float64 radius_m
