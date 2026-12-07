# IoD-SF — Experimental Manual

**Case Study:** Aqaba Maritime Logistics and Autonomous UAV Operations

**Version:** 1.0

## 1. Overview

IoD-SF integrates ROS 2, PX4 SITL, Gazebo and ns-3 to evaluate communication performance, communication-aware mission UAV selection, autonomous mission execution and mission recovery.

The Aqaba maritime case study supports shore-to-vessel delivery, vessel-to-shore delivery and port surveillance. The implementation follows the framework architecture described in the accompanying research paper, *An Integrated Simulation Framework for Comprehensive Evaluation of Internet of Drones Systems* (submitted to Drones, MDPI).

## 2. Software Environment

| Software | Version |
| --- | --- |
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| PX4 SITL | v1.17.0-alpha1 |
| Gazebo | 8.11.0 (Harmonic) |
| ns-3 | 3.38 |
| QGroundControl | 5.0.8 |

Additional requirements: Python 3, Micro XRCE-DDS Agent, PX4 ROS 2 interfaces, Cyclone DDS and Chrony. Independent experimental measurements also use iPerf3 and packet capture/analysis tools. DoS experiments use hping3.

## 3. Network Configuration

| Component | IP address | MAVLink UDP port |
| --- | --- | --- |
| UAV1 (Leader) | 10.0.0.11 | 14550 |
| UAV2 | 10.0.0.12 | 14560 |
| UAV3 | 10.0.0.13 | 14570 |
| UAV4 | 10.0.0.14 | 14580 |
| UAV5 | 10.0.0.15 | 14590 |
| GCS | 10.0.0.100 | — |
| Measurement gateway | 10.0.0.1 | — |
| Attacker | 10.0.0.10 | — |

Out-of-band addresses: ns-3 host `192.168.0.128`; measurement gateway `192.168.0.129`.

| Port | Purpose |
| --- | --- |
| 5202–5205 | Independent iPerf3 measurements |
| 5600 | Candidate-to-Leader UDP probes |
| 5701 | Position data to measurement gateway |
| 5702 | Position data to ns-3 |
| 5703 | RSSI feedback from ns-3 |
| 5704 | RSSI feedback to Leader UAV |
| 8888 | Micro XRCE-DDS Agent |

## 4. Main Parameters

| Parameter | Value |
| --- | --- |
| Wireless network | IEEE 802.11g ad hoc, real-time |
| Propagation | Log-Distance and Nakagami |
| PHY data/control rates | 24/12 Mbps |
| Transmit power | 20 dBm |
| CCA threshold / receiver sensitivity | −82 / −92 dBm |
| Active UAVs | 1–5 |
| Minimum battery | 20% |
| Status timeout | 4 s |
| RSSI normalization | −92 to −40 dBm |
| Delay / variation normalization references | 100 / 25 ms |
| Proximity reference distance | 100 m |
| CQ weights (PDR, RSSI, delay, variation) | 0.40, 0.15, 0.25, 0.20 |
| Suitability weights (battery, proximity, CQ) | 0.35, 0.25, 0.40 |

Allocator defaults (implementation-specific):

| Parameter | Value |
| --- | --- |
| UDP probe frequency | 5 Hz |
| Rolling measurement window | 5 s |
| RSSI freshness threshold | 2.5 s |
| Leader position update frequency | 2 Hz |
| Metrics logging interval | 1 s |

## 5. Execution

1. Configure the VM network, TAP interfaces and Linux bridges using `../ns3/setup_taps_bridges_aqaba_v23_experimental.sh`.
2. Start `../measurement/measurement_gateway_aqaba_v23_experimental.py` and the ns-3 scenario `../ns3/uav_aqaba_80211g_v23_experimental.cc`. Enable Nakagami (`--enableNakagami=true`) and verify connectivity.
3. Synchronize endpoint clocks using Chrony. Check `chronyc tracking` and `chronyc sources -v`.
4. Start QGroundControl, Micro XRCE-DDS Agent, PX4 SITL and Gazebo on the appropriate machines. See the [PX4 startup guide](../px4/startup_commands/README.md).
5. Start the Leader allocator and candidate mission executors in the configured ROS 2 environment.
6. Verify UAV status, position forwarding, UDP probes, RSSI feedback and CQ readiness.
7. Start independent experimental measurements when required, then submit a mission request and monitor execution.
8. Save the results for each run separately.

Leader UAV:

```bash
python3 ../ros2/leader/leader_mission_allocator_aqaba_v23_experimental.py
```

Candidate UAV (example UAV2; use the corresponding ID on UAV3–UAV5):

```bash
python3 ../ros2/mission_uav/uav_mission_executor_aqaba_v23_experimental.py --uav_id 2
```

Mission Backend Service requests (run in a configured ROS 2 environment):

```bash
ros2 topic pub --once /mission/request std_msgs/msg/String "{data: 'start_shore_to_vessel_delivery'}"
```

Other supported requests: `start_vessel_to_shore_delivery` and `start_port_surveillance`.

## 6. Measurement Methods

### 6.1 Integrated Operational Monitoring

The Leader UAV calculates PDR and mean one-way delay from timestamped, sequence-numbered UDP probes. Packet delay variation is the mean absolute difference between consecutive received probe delays. RSSI is obtained from ns-3 through the measurement gateway.

These four metrics are used to calculate CQ. At least two received probe samples and fresh RSSI are required for CQ readiness. Operational monitoring does not require iPerf3, PCAP files or offline analysis.

### 6.2 Independent Experimental Measurements

- PDR and receiver-reported jitter: iPerf3 UDP measurements.
- One-way delay: matched transmission and reception timestamps from synchronized packet captures.
- Mission performance: selection, progress, failure detection, reassignment and checkpoint-based continuation records.

## 7. Experimental Cases

| Case | Description |
| --- | --- |
| E1 | Baseline without attack |
| E2 | Communication performance under varying DoS intensity and IoD scale |
| E3 | Mission UAV selection under pre-assignment DoS |
| E4 | Mission reassignment and continuation under mid-mission DoS |

The experimental configurations and parameters are described in Tables 3–5 of the accompanying research paper. The UDP flooding experiments use a 600-byte payload and a duration of 60 seconds.

The number of active UAVs varies according to the experimental case, while the ns-3 topology supports five UAV endpoints.

## 8. Results and Reproducibility

The integrated operational monitoring mechanism generates the following CSV files:

```text
aqaba_link_probes_v23_probe_based_revised.csv
aqaba_operational_metrics_v23_probe_based_revised.csv
mission_selection_v23_probe_based_revised.csv
```

Operational packet delay variation is recorded using the `delay_variation_ms` field.

The experimental results, operational logs, ns-3 RSSI measurements, and independent experimental outputs are maintained separately.

For PCAP-based experiments, packet capture must be enabled either in the ns-3 configuration or on both the Leader UAV and the Mission UAV communicating with it.

To support reproducibility, record the software versions, experimental parameters, number of active UAVs, and clock synchronization settings for each experimental run.

The current implementation follows the framework architecture described in the accompanying research paper.

## Contact

Yousef A. Yaseen — The University of Jordan  
Email: y.yaseen@ju.edu.jo
