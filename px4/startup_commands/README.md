# IoD-SF — PX4 SITL Startup Commands

**Case Study:** Aqaba Maritime Logistics and Autonomous UAV Operations

**Version:** 1.0

## 1. Purpose

This document describes the manual PX4 SITL startup procedure for the Aqaba v23 Experimental implementation. Each UAV runs its own PX4 SITL instance and Gazebo simulation environment on a separate UAV VM.

## 2. Prerequisites

Install PX4 SITL, Gazebo Harmonic, ROS 2 Humble, Micro XRCE-DDS Agent and the required PX4 ROS 2 interfaces. Build PX4 SITL before launching the executable below. Install the Aqaba world and its associated models, preserving their resource paths and third-party licensing requirements.

The launch commands below follow the recorded v23 execution notes. Confirm the PX4 revision and world selection before reproducing published results.

## 3. Start Micro XRCE-DDS Agent

On each UAV VM, in a separate terminal:

```bash
micro-xrce-dds-agent udp4 -p 8888
```

## 4. Configure Gazebo

On each UAV VM, in the PX4 terminal (the resource path is needed for the custom world):

```bash
cd ~/PX4-Autopilot
export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH=$HOME/aqaba_maritime_sim/worlds:$HOME/aqaba_maritime_sim/models:$HOME/PX4-Autopilot/Tools/simulation/gz/models:${GZ_SIM_RESOURCE_PATH}
```

If using the custom Aqaba world, place aqaba_port.sdf in ~/PX4-Autopilot/Tools/simulation/gz/worlds/ and retain the required models under ~/aqaba_maritime_sim/models/.

## 5. Launch PX4 SITL

Execute only the command corresponding to the UAV VM.

### UAV1 — Leader

```bash
PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 1
```

### UAV2 — Candidate

```bash
PX4_GZ_MODEL_POSE="0,10" PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 2
```

### UAV3 — Candidate

```bash
PX4_GZ_MODEL_POSE="0,12" PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 3
```

### UAV4 — Candidate

```bash
PX4_GZ_MODEL_POSE="0,15" PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 4
```

### UAV5 — Candidate

```bash
PX4_GZ_MODEL_POSE="0,20" PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 ./build/px4_sitl_default/bin/px4 -i 5
```

The recorded v23 commands do not explicitly select the Aqaba world. Verify the world loaded on every VM before formal experiments.

## 6. Configure MAVLink

In the corresponding PX4 console, use the recorded MAVLink configuration for that UAV. Check existing MAVLink instances before starting another instance.

Execute only the corresponding command (UAV1–UAV5, respectively):

```text
mavlink start -x -u 14550 -t 10.0.0.100 -r 1000000
mavlink start -x -u 14560 -t 10.0.0.100 -r 1000000
mavlink start -x -u 14570 -t 10.0.0.100 -r 1000000
mavlink start -x -u 14580 -t 10.0.0.100 -r 1000000
mavlink start -x -u 14590 -t 10.0.0.100 -r 1000000
```

Start QGroundControl on the GCS VM and verify vehicle connectivity.

## 7. Verify ROS 2 connectivity

Use the same middleware configuration throughout the experiment. The recorded ROS 2 workspace setup is shown below; adapt the workspace path to your installation.

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
source /opt/ros/humble/setup.bash
source ~/ws_offboard_control/install/local_setup.bash
ros2 daemon stop
```

Example verification on UAV2:

```bash
ros2 topic list | grep /px4_2
ros2 topic echo /px4_2/fmu/out/vehicle_global_position --once
ros2 topic echo /px4_2/fmu/out/battery_status --once
```

Verify the corresponding namespaces and topics for all participating UAVs before starting mission coordination.

## 8. Related documentation

Continue with the [experimental manual](../../docs/experimental_manual.md) for mission coordination, experimental procedures and data collection.
