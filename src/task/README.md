# Task 目录说明

本目录存放各兵种的主程序，`test/` 子目录存放测试用例。

## 主程序

### 步兵（Standard）

| 文件 | 设备 | 线程 | 说明 |
|------|------|------|------|
| `standard.cpp` | CBoard (CAN) | 单线程 | 基础步兵自瞄，仅发送 yaw/pitch 位置指令 |
| `standard_mpc.cpp` | Gimbal (串口) | 多线程 | MPC 规划步兵，发送 pos/vel/acc，支持自瞄 + 打符 |
| `mt_standard.cpp` | CBoard (CAN) | 多线程 | 多线程步兵，检测与主循环分离，支持自瞄 + 打符 |

```bash
./build/standard configs/standard3.yaml
./build/standard_mpc configs/standard4.yaml
./build/mt_standard configs/standard3.yaml
```

### 无人机（UAV）

| 文件 | 设备 | 线程 | 说明 |
|------|------|------|------|
| `uav.cpp` | CBoard (CAN) | 单线程 | 无人机自瞄 + 打符，按模式切换 |
| `uav_debug.cpp` | CBoard (CAN) | 单线程 | 无人机调试版，含重投影可视化和 PlotJuggler 数据输出 |

```bash
./build/uav configs/uav.yaml
./build/uav_debug configs/uav.yaml
```

### 哨兵（Sentry）

| 文件 | 设备 | 线程 | 说明 |
|------|------|------|------|
| `sentry.cpp` | CBoard (CAN) | 单线程 | 哨兵基础版，全向感知 + ROS2 通信 |
| `sentry_multithread.cpp` | CBoard (CAN) | 多线程 | 哨兵多线程版，全向感知 + ROS2 |
| `sentry_bp.cpp` | CBoard (CAN) | 单线程 | 哨兵 + 后置摄像头，全向感知 + ROS2 |
| `sentry_debug.cpp` | CBoard (CAN) | 单线程 | 哨兵调试版，含可视化 + ROS2 |

```bash
./build/sentry configs/sentry.yaml
./build/sentry_multithread configs/sentry.yaml
```

### 调试程序（Debug）

| 文件 | 设备 | 线程 | 说明 |
|------|------|------|------|
| `auto_aim_debug_mpc.cpp` | Gimbal (串口) | 多线程 | 自瞄 MPC 调试，含重投影可视化和 PlotJuggler 数据 |
| `mt_auto_aim_debug.cpp` | CBoard (CAN) | 多线程 | 多线程自瞄调试，含可视化，支持自瞄 + 打符 |
| `auto_buff_debug.cpp` | CBoard (CAN) | 单线程 | 打符调试，含可视化和 PlotJuggler 数据 |
| `auto_buff_debug_mpc.cpp` | Gimbal (串口) | 单线程 | 打符 MPC 调试，含可视化和 PlotJuggler 数据 |

```bash
./build/auto_aim_debug_mpc configs/sentry.yaml
./build/mt_auto_aim_debug configs/sentry.yaml
./build/auto_buff_debug configs/uav.yaml
./build/auto_buff_debug_mpc configs/uav.yaml
```

## 设备对比

- CBoard (CAN)：通过 CAN 总线通信，发送 `Command{control, shoot, yaw, pitch}`，适用于 C 板下位机
- Gimbal (串口)：通过 USB 串口通信，发送 `pos/vel/acc`，配合 MPC 规划器使用，适用于达妙 MC02

## 测试用例

测试用例位于 `test/` 子目录，用于单独验证各模块功能，详见 [test/](test/) 目录。
