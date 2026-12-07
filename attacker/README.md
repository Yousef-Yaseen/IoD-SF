**Framework:** IoD-SF
**Case Study:** Aqaba Maritime Logistics and Autonomous UAV Operations
**Version:** 1.0

# Attacker VM

The Attacker VM is used to evaluate communication resilience and mission recovery in the isolated IoD-SF simulation environment.

## 1. Configuration

| Parameter | Value |
| --- | --- |
| Operating system | Ubuntu 22.04 |
| Attacker IP address | 10.0.0.10/24 |
| Traffic generation tool | hping3 |

## 2. Installation and Verification

```bash
sudo apt update
sudo apt install hping3
hping3 --version
ip -br addr
ip route
```

Verify that the VM is connected only to the isolated experimental network.

## 3. Experimental Cases

| Case | Description |
| --- | --- |
| E1 | Baseline without attack |
| E2 | Varying DoS intensity and IoD scale |
| E3 | Pre-assignment DoS |
| E4 | Mid-mission DoS |

## 4. UDP Flooding Configuration

The documented experiments use hping3 with a 600-byte UDP payload and a 60-second duration. Follow Tables 3–5 of the accompanying research paper for the experiment-specific conditions. Confirm the target and destination port against the original execution records.

## 5. Experimental Records

Record the experimental case, target, traffic load, duration, number of active UAVs, and start and stop times.

See the [experimental manual](../docs/experimental_manual.md) for the overall methodology and the [measurement guide](../measurement/README.md) for independent iPerf3 measurements and packet capture procedures.

Conduct all security experiments only in an authorized, isolated simulation environment.
