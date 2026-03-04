#pragma once

#include <cstdint>

// 帧头定义
#define FRAME_HEADER_0 'M'  // 0x4D
#define FRAME_HEADER_1 'R'  // 0x52

// 数据包 ID（已废弃，使用帧头识别）
#define ID_MCU (0xC4)
#define ID_REF (0xA8)

// MCU 数据结构（MCU -> 上位机）
typedef struct __attribute__((packed))
{
    uint8_t head[2];        // 帧头 'M' 'R'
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
    DataMCU_t data;
    uint16_t crc16;
} PackageMCU_t;

// 裁判系统数据结构（保持不变）
typedef struct __attribute__((packed))
{
    uint16_t remain_hp;         // 剩余血量
    uint8_t game_progress : 4;  // 比赛进度
    uint16_t stage_remain_time; // 比赛剩余时间
} DataReferee_t;

typedef struct __attribute__((packed))
{
    uint8_t id;
    DataReferee_t data;
    uint16_t crc16;
} PackageReferee_t;

// AI 控制数据结构（上位机 -> MCU）
typedef struct __attribute__((packed))
{
    uint8_t head[2];     // 帧头 'M' 'R'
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
    uint8_t reserved;    // 预留字段
} DataAI_t;

typedef struct __attribute__((packed))
{
    DataAI_t data;
    uint16_t crc16;
} PackageAI_t;
