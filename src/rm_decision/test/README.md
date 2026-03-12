# 简单导航测试脚本

## 快速使用

```bash
# 直接运行
python3 src/rm_decision/test/simple_nav_test.py

# 或者通过 ros2 run
ros2 run rm_decision simple_nav_test.py
```

## 修改目标点

直接编辑 `simple_nav_test.py` 文件中的 `waypoints` 列表：

```python
# 格式: [x, y, angle, max_speed, tolerance, name]
self.waypoints = [
    [0.0, 0.0, 0.0, 1.0, 0.15, "起点"],
    [1.0, 0.0, 0.0, 1.5, 0.15, "右"],
    [1.0, 1.0, math.pi/2, 1.5, 0.15, "右上"],
    [0.0, 1.0, math.pi, 1.5, 0.15, "左上"],
    [0.0, 0.0, 0.0, 1.0, 0.15, "回到起点"],
]
```

### 参数说明

- `x, y`: 目标坐标（米）
- `angle`: 目标角度（弧度）
  - 0° = 0
  - 90° = math.pi/2 = 1.57
  - 180° = math.pi = 3.14
  - -90° = -math.pi/2 = -1.57
- `max_speed`: 最大速度（米/秒）
- `tolerance`: 到达容差（米）
- `name`: 目标点名称（用于日志显示）

## 示例输出

```
[simple_nav_test]: ========================================
[simple_nav_test]: 简单导航测试脚本启动
[simple_nav_test]: 目标点数量: 5
[simple_nav_test]: ========================================
[simple_nav_test]:   [0] 起点: (0.00, 0.00, 0°) speed=1.0 tol=0.15
[simple_nav_test]:   [1] 右: (1.00, 0.00, 0°) speed=1.5 tol=0.15
[simple_nav_test]:   [2] 右上: (1.00, 1.00, 90°) speed=1.5 tol=0.15
[simple_nav_test]:   [3] 左上: (0.00, 1.00, 180°) speed=1.5 tol=0.15
[simple_nav_test]:   [4] 回到起点: (0.00, 0.00, 0°) speed=1.0 tol=0.15
[simple_nav_test]: ========================================
[simple_nav_test]: 📍 发送目标点 [1/5] 起点: (0.00, 0.00, 0°) speed=1.0
[simple_nav_test]: 🚗 导航中 [1/5] 起点: 距离=0.50m 状态=1 (5s)
[simple_nav_test]: ✓ 到达目标点 [1/5] 起点 (用时 8.2秒)
[simple_nav_test]: 📍 发送目标点 [2/5] 右: (1.00, 0.00, 0°) speed=1.5
...
[simple_nav_test]: ✅ 所有目标点完成！
```

## 优点

- ✅ 无需编译，直接运行
- ✅ 修改目标点只需编辑 Python 代码
- ✅ 代码简单易懂
- ✅ 实时显示导航进度
- ✅ 自动处理超时和失败

## 与 C++ 版本对比

| 特性 | Python 脚本 | C++ test_nav_node |
|------|------------|-------------------|
| 修改目标点 | 编辑 Python 代码 | 编辑 YAML 配置 |
| 运行方式 | 直接运行 | 需要编译 |
| 灵活性 | 高（可随时修改） | 中（需重新编译） |
| 性能 | 足够 | 更高 |
| 适用场景 | 快速测试 | 生产环境 |

推荐使用 Python 脚本进行快速测试！
