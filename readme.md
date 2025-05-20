# mc_svlr

## mc_rtc configuration 

```yaml
MainRobot: UR10

Enabled: MCSLVRController

Timestep: 0.002

# Set a LogPolicy suitable for real-time
LogPolicy: threaded

RTDE:
  ControlMode: Position

  ur5e: # Name of the robot in the controller
    ip: "localhost"

  ur10:
    ip: 192.168.1.3
```