# Atomic message: an epoch/status from another map cannot authorize this grid.
# Header must equal grid.header; its stamp is the observation reference time.
# grid contains ONLY nav_cost with Nav2 values 0..255, not OccupancyGrid -1/0..100.
# NaN/255 mean unknown. No candidate elevation implies permission to fill costs.
std_msgs/Header header
uint64 epoch
bool geometry_verified
bool capabilities_verified
bool source_healthy
grid_map_msgs/GridMap grid
