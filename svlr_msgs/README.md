# svlr_msgs

ROS 2 messages sent by the bridge (`scripts/svlr_bridge.py`) to `MCSVLRController`:

- `Action`: a target end-effector `pose` (`geometry_msgs/Pose`) and a `gripper_cmd` (`std_msgs/Int16`, raw Robotiq position: 0 open, 255 closed).
- `Actions`: a `header` and a list of `Action`.

Originally written by [Bastien Muraccioli](https://github.com/bastien-muraccioli) in [bastien-muraccioli/svlr_msgs](https://github.com/bastien-muraccioli/svlr_msgs) The message definitions are unchanged.

The post-create script of the devcontainer builds and installs it before the controller. To build it manually:

```bash
cmake -S svlr_msgs -B svlr_msgs/build -DCMAKE_INSTALL_PREFIX="$HOME/workspace/install"
cmake --build svlr_msgs/build
cmake --install svlr_msgs/build
```
