**Framework:** IoD-SF
**Case Study:** Aqaba Maritime Logistics and Autonomous UAV Operations
**Version:** 1.0

# Mission Backend Service

ROS 2 CLI mission request source (not a standalone backend application).

```bash
ros2 topic pub --once /mission/request std_msgs/msg/String "{data: 'start_shore_to_vessel_delivery'}"
ros2 topic pub --once /mission/request std_msgs/msg/String "{data: 'start_vessel_to_shore_delivery'}"
ros2 topic pub --once /mission/request std_msgs/msg/String "{data: 'start_port_surveillance'}"
```
