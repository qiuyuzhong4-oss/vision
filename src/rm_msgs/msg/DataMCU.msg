# MCU 状态数据 (MCU -> 上位机)

uint8 mode              # 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
float32 q0              # 四元数 w
float32 q1              # 四元数 x
float32 q2              # 四元数 y
float32 q3              # 四元数 z
float32 yaw             # 偏航角
float32 yaw_vel         # 偏航角速度
float32 pitch           # 俯仰角
float32 pitch_vel       # 俯仰角速度
float32 bullet_speed    # 弹速
uint16 bullet_count     # 子弹累计发送次数
