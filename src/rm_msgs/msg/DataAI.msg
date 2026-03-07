# AI 控制数据 (上位机 -> MCU)

uint8 mode          # 0: 不控制, 1: 控制云台但不开火, 2: 控制云台且开火
float32 yaw         # 目标偏航角
float32 yaw_vel     # 偏航角速度
float32 yaw_acc     # 偏航角加速度
float32 pitch       # 目标俯仰角
float32 pitch_vel   # 俯仰角速度
float32 pitch_acc   # 俯仰角加速度
float32 vx          # X 方向速度
float32 vy          # Y 方向速度
float32 wz          # Z 方向角速度
uint8 reserved      # 预留字段（用于传递底盘模式等）
