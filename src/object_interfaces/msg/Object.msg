uint8 FOOD=0
uint8 TOOL=1
uint8 INSTRUMENT=2
uint8 MEDICINE=3

uint8 class_id

# 跟踪模块分配的目标编号；同类别的不同目标使用不同编号。
uint32 track_id

# 当前帧的检测置信度，范围 [0, 1]。
float32 confidence

# 方块几何中心，单位 m；原点为深度光心，X 向右、Y 向下、Z 向前。
geometry_msgs/Point position

# 单位 rad；相机水平放置，绕 -Y 轴，以 +Z 为零方向，向左为正。
# 按 90 度等价处理，范围 [-pi/4, pi/4)；仅在 yaw_valid 为真时使用。
float64 yaw
bool yaw_valid
