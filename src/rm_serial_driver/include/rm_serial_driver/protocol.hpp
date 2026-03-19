#pragma once

#include <cstdint>

// 数据包 ID 定义
#define ID_MCU (0xC4)  // MCU 数据包
#define ID_REF (0xA8)  // 裁判系统数据包
#define ID_AI  (0xB5)  // AI 控制数据包

// MCU 数据结构（MCU -> 上位机）
typedef struct __attribute__((packed))
{
    uint8_t mode;           // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
    float q[4];             // 四元数 wxyz 顺序
    float yaw;              // 偏航角
    float yaw_vel;          // 偏航角速度
    float pitch;            // 俯仰角
    float pitch_vel;        // 俯仰角速度
    float bullet_speed;     // 弹速
    uint16_t bullet_count;  // 子弹累计发送次数
} DataMCU_t;

typedef struct __attribute__((packed))
{
    uint8_t id;         // 数据包 ID: 0xC4
    DataMCU_t data;
    uint16_t crc16;
} PackageMCU_t;

// 裁判系统数据结构
typedef struct __attribute__((packed))
{
    uint16_t remain_hp;         // 剩余血量
    uint8_t game_progress : 4;  // 比赛进度
    uint16_t stage_remain_time; // 比赛剩余时间
} DataReferee_t;

typedef struct __attribute__((packed))
{
    uint8_t id;         // 数据包 ID: 0xA8
    DataReferee_t data;
    uint16_t crc16;
} PackageReferee_t;

// AI 控制数据结构（上位机 -> MCU）

#define AI_CHASSIS_ROTOR (1u << 0)  // bit0: 底盘小陀螺
#define AI_GIMBAL_SEARCH (1u << 1)  // bit1: 云台搜索模式
#define AI_RESERVED_BIT2 (1u << 2)  // bit2: 预留
#define AI_RESERVED_BIT3 (1u << 3)  // bit3: 预留
#define AI_RESERVED_BIT4 (1u << 4)  // bit4: 预留
#define AI_RESERVED_BIT5 (1u << 5)  // bit5: 预留
#define AI_RESERVED_BIT6 (1u << 6)  // bit6: 预留
#define AI_RESERVED_BIT7 (1u << 7)  // bit7: 预留
typedef struct __attribute__((packed))
{
    uint8_t mode;        // 0: 不控制, 1: 控制云台但不开火, 2: 控制云台且开火
    float yaw;           // 目标偏航角
    float yaw_vel;       // 偏航角速度
    float yaw_acc;       // 偏航角加速度
    float pitch;         // 目标俯仰角
    float pitch_vel;     // 俯仰角速度
    float pitch_acc;     // 俯仰角加速度
    float vx;            // X 方向速度
    float vy;            // Y 方向速度
    float wz;            // Z 方向角速度
    uint8_t reserved;    // 标志位: bit0-底盘小陀螺 | bit1-云台搜索 | bit2~7-预留
} DataAI_t;

typedef struct __attribute__((packed))
{
    uint8_t id;         // 数据包 ID: 0xB5
    DataAI_t data;
    uint16_t crc16;
} PackageAI_t;
