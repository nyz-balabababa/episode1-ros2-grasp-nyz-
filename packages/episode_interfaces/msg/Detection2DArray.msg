# header 保留对应输入帧的时间戳和坐标系。
std_msgs/Header header
uint32 image_width
uint32 image_height
# valid=true 且 detections 为空表示该帧未检出目标；false 表示结果不可用。
bool valid
string status
float32 inference_ms
Detection2D[] detections
