# Host request interval; not an encoder timestamp or hardware synchronization.
std_msgs/Header header
string tool_frame_id
float64[16] base_tool
float64[6] joint_positions
int64 request_start_ns
int64 request_end_ns
bool convention_verified
