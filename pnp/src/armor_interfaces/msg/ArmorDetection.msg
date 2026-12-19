# 包含原图的时间戳和坐标系
std_msgs/Header header

# 装甲板的4个顶点像素浮点坐标 (0~3 有序)
# 如果没检测到目标，这个数组必须是空的 []，不能填 0
geometry_msgs/Point[] corners
