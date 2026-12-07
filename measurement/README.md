**Framework:** IoD-SF
**Case Study:** Aqaba Maritime Logistics and Autonomous UAV Operations
**Version:** 1.0

# Communication Measurements

IoD-SF supports integrated operational monitoring and independent experimental communication measurements.

## 1. Operational Monitoring

The `measurement_gateway_aqaba_v23_experimental.py` script exchanges UAV position information and RSSI measurements between the Leader UAV and ns-3.

The integrated monitoring mechanism calculates PDR, one-way delay, packet delay variation, and communication quality (CQ) without requiring external measurement tools.

## 2. Installation

```bash
sudo apt update
sudo apt install -y iperf3 tcpdump chrony
```

## 3. Independent iPerf3 Measurements

On the receiving VM:

```bash
iperf3 -s
```

On the transmitting VM, an example measurement targeting the GCS is:

```bash
iperf3 -c 10.0.0.100 -u -b 50K -l 200 -t 30
```

Adjust the destination IP address, port, bitrate, payload size, and duration according to the experimental configuration.

iPerf3 provides packet loss, jitter, and throughput measurements. PDR is calculated as 100% minus packet loss percentage.

## 4. Packet Capture

Capture UDP traffic at the communicating endpoints:

```bash
sudo timeout 60 tcpdump -i ens33 -n -w capture.pcap \
'udp and src host 10.0.0.12 and dst host 10.0.0.11'
```

Alternatively, enable PCAP logging in ns-3.

Ensure clock synchronization using Chrony when calculating one-way delay from endpoint packet captures.

## 5. Results

Maintain operational logs and independent experimental measurements separately. Operational packet delay variation and iPerf3 jitter use different estimation methods.

For further details, see the [Experimental Manual](../docs/experimental_manual.md).
