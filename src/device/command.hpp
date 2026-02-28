#ifndef DEVICE__COMMAND_HPP
#define DEVICE__COMMAND_HPP

namespace device
{
struct Command
{
  bool control;
  bool shoot;
  double yaw;
  double pitch;
  double horizon_distance = 0;  //无人机专有
};

}  // namespace device

#endif  // DEVICE__COMMAND_HPP