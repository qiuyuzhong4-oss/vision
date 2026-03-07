source /opt/ros/humble/setup.bash
source ~/MOVE_AI/install/setup.bash

cmake -B build
make -C build/ -j $(nproc)