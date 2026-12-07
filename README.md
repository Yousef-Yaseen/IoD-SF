# IoD-SF — Internet of Drones Simulation Framework

IoD-SF integrates ROS 2, PX4 SITL, Gazebo and ns-3 to evaluate communication performance, communication-aware mission coordination and mission continuity in multi-UAV systems.

**Case Study:** Aqaba Maritime Logistics and Autonomous UAV Operations

**Version:** 1.0

## Overview

The framework connects individual UAV flight simulations to an emulated IEEE 802.11g ad hoc network. A Leader UAV evaluates candidate UAVs using battery level, proximity and communication quality (PDR, RSSI, delay and jitter). The Aqaba maritime case study considers port surveillance, shore-to-vessel delivery and vessel-to-shore delivery, including mission reassignment and checkpoint-based continuation.

## Environment

| Component | Version |
|---|---|
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| PX4 SITL | v1.17.0-alpha1 |
| Gazebo Harmonic | 8.11.0 |
| ns-3 | 3.38 |
| QGroundControl | v5.0.8 (64-bit) |

Additional dependencies include Micro XRCE-DDS Agent, compatible PX4 ROS 2 interfaces, Cyclone DDS, Python 3, Chrony, iPerf3, packet capture tools, and hping3.

## Documentation

- [PX4 SITL startup guide](px4/startup_commands/README.md)
- [Experimental manual](docs/experimental_manual.md)
- [Attacker VM](attacker/README.md)
- [Mission Backend Service](mission_backend_service/mission_backend_service.md)
- [Experimental results](datasets/results/)
- [Operational logs](datasets/operational_logs/)

The experimental manual describes network configuration, measurement settings, execution workflow, the E1–E4 evaluation cases and data collection.

## Getting started

1. Prepare the virtual machines and required software.
2. Configure the Linux bridges, TAP interfaces and ns-3 network.
3. Initialize the measurement gateway and synchronize endpoint clocks.
4. Start PX4 SITL, Gazebo, QGroundControl and ROS 2 using the startup guide.
5. Start the leader allocator and candidate mission executors; verify communication measurements before requesting a mission.
6. Follow the experimental manual for the selected evaluation case.

## Research and Reproducibility

The implementation follows the framework described in the accompanying research paper.

**Title:** An Integrated Simulation Framework for Comprehensive Evaluation of Internet of Drones Systems

**Authors:** Yousef A. Yaseen, Iman Almomani, and Mousa Al-Akhras

**Status:** Submitted to Drones (MDPI)

## Contact

**Yousef A. Yaseen**  
King Abdullah II School of Information Technology, The University of Jordan, Amman 11942, Jordan  
Intelligent Cybersecurity Engineering Research Group (ICE), The University of Jordan, Amman 11942, Jordan  
Email: <y.yaseen@ju.edu.jo>
