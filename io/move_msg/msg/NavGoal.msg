# 导航目标

uint8 MODE_PID=0
uint8 MODE_NAV=1

uint8 control_mode      # 控制模式: 0=PID, 1=NAV
float32 x               # 目标 X 坐标 (map)
float32 y               # 目标 Y 坐标 (map)
float32 angle           # 目标角度 (-pi ~ pi)
float32 max_speed       # 最大线速度 (PID 模式使用)
float32 tolerance       # 到达容差
