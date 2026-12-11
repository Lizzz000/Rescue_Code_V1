# Copyright 2026 li
# SPDX-License-Identifier: Apache-2.0
# detect_node 对单帧原图的 field（场地定位）识别结果，是 field 链路唯一的几何数据源。
# detect_node → /detect_node/field/results（每帧至多一条，含无效观测）；供任务、串口桥和上位机订阅。

# 每张源图像最多一条观测；未产生可发布正式几何时也发布无效观测以清空旧结果。
# corners/左右区域/split_line/candidate_corners 为源画面坐标，x/y 各除以图像宽/高，z=0。
# 画外角点保留超出 [0,1] 的坐标；BEV 尺寸和 split_x/measured 使用鸟瞰像素。
# 置信度、占比、评分及 jump_ratio 为无量纲诊断，不能把所有 split_* 字段都当作像素。
uint8 EDGE_MEASURED=0
uint8 EDGE_PREDICTED=1
uint8 EDGE_LOST=2
std_msgs/Header header
# header 沿用源图像时间；下方几何属于该帧，不是状态发布时刻的新观测。
# 至少有一种已确认区域时为真；无效观测的 committed／switched 为 false。
bool valid
# state 表示 SEARCH／LOCATE／TRACK；quality 另描述保持、越界或回退。
string state
string quality
string reason
# 消费安全区几何须同时检查 valid 与 committed；候选和 HOLD 诊断不能代替正式结果。
bool committed
bool switched
string hold_reason
# 每种区域独立发布，角点按左上、右上、右下、左下排列。该区域未测得时数组为空。
# corners 只表示整个安全区内框。left_region 和 right_region 分别表示黑带中线的左右半区。
geometry_msgs/Point32[<=4] corners
geometry_msgs/Point32[<=4] left_region
geometry_msgs/Point32[<=4] right_region
# 三个中心独立有效。由各自四边形的对角线交点得到。
omni_interfaces/FieldCenter whole_center
omni_interfaces/FieldCenter left_center
omni_interfaces/FieldCenter right_center
# 任一半区有效时携带黑带中线上、下端点，端点同时作为对应半区的边界顶点。
geometry_msgs/Point32[<=2] split_line
# candidate_corners 仅供调试显示，不参与左右区中心或 CAN 目标计算。
geometry_msgs/Point32[<=4] candidate_corners
# 边缘顺序为上/右/下/左，取值同 EDGE_*。
uint8[4] edge_states [2, 2, 2, 2]
# 预测边包含候选先验补全，不仅是上一帧运动外推；此字段统计实测边数量。
uint8 measured_edges
# 鸟瞰宽高和下方分界位置使用 BEV 像素。没有鸟瞰诊断时宽高同时为 0。
uint32 bev_width
uint32 bev_height
# split_x 是采用的鸟瞰分界位置；split_measured 是测量值，二者可能不同。
float64 split_x
float64 split_measured
bool split_suspect
# split_confidence 与 red_ratio 取值 [0,1]；score 是加权启发式得分，不是概率。
float64 split_confidence
float64 red_ratio
float64 score
float64 jump_ratio
