uint8 FOOD=0
uint8 TOOL=1
uint8 INSTRUMENT=2
uint8 MEDICINE=3

uint8 class_id

# 跟踪模块分配的目标编号；同类别的不同目标使用不同编号。
uint32 track_id

# 当前帧的检测置信度，范围 [0, 1]。
float32 confidence

# RGB 框中央面积占 1/4、宽高各占 50% 的区域内有效深度 XYZ 均值，经三维滤波。
# 单位 m；原点为原深度光心，X 向右、Y 向下、Z 向前。
geometry_msgs/Point position
