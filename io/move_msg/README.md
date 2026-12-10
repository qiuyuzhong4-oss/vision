# msg

MOVE AI 的 ROS 2 自定义消息包。消息字段沿用原 `rm_msgs` 包定义，ROS 包名使用 `move_msg`（源码目录仍为 `io/msg`）。

```bash
cd ~/MOVE_AI
colcon build --base-paths src io --packages-select move_msg
source install/setup.bash
```

C++ 类型使用 `move_msg::msg::DataAI` 等，Python 类型从 `move_msg.msg` 导入；话题名称保持原项目约定。
