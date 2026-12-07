#!/usr/bin/env python3

# ============================================================
# Framework: IoD-SF
# Case Study: Aqaba Maritime Logistics and Autonomous UAV Operations
# Version: 1.0
# Author: Yousef A. Yaseen
# Email: y.yaseen@ju.edu.jo
#
# Component: Leader Mission Allocator
#
# Description:
# Communication-aware mission UAV selection based on battery
# state, proximity, and communication quality (CQ).
# ============================================================

import csv
import json
import math
import os
import time
import socket
import uuid
from typing import Dict, Optional, Set, Tuple
from collections import defaultdict, deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from px4_msgs.msg import VehicleGlobalPosition, VehicleLocalPosition


def haversine_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    radius_m = 6_371_000.0
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    a = max(0.0, min(1.0, a))
    return radius_m * 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


class LeaderMissionAllocatorAqabaV23Experimental(Node):
    EXECUTORS = (2, 3, 4, 5)

    def __init__(self) -> None:
        super().__init__("leader_mission_allocator_aqaba_v23_experimental")

        self.minimum_battery = 0.20
        self.continuation_battery = float(os.getenv("AQABA_CONTINUATION_BATTERY", "0.20"))
        self.allocator_boot_id = uuid.uuid4().hex
        self.status_timeout_s = 4.0
        self.active_failure_timeout_s = 6.0
        self.progress_timeout_s = 7.0
        self.assignment_ack_timeout_s = 15.0
        self.assignment_retry_period_s = 1.0
        self.maximum_assignment_retries = 10
        self.resume_start_grace_s = 10.0
        self.retry_period_s = 2.0
        self.recovery_stabilization_s = 5.0
        self.maximum_continuation_attempts = 4

        # Full operational communication-aware suitability.
        self.battery_weight = 0.35
        self.proximity_weight = 0.25
        self.cq_weight = 0.40
        self.proximity_scale_m = 100.0

        # Operational Candidate -> Leader probes.
        self.link_probe_port = int(os.getenv("AQABA_LINK_PROBE_PORT", "5600"))
        self.link_probe_hz = float(os.getenv("AQABA_LINK_PROBE_HZ", "5"))
        self.metric_window_s = float(os.getenv("AQABA_METRIC_WINDOW_S", "5"))
        self.cq_freshness_s = float(os.getenv("AQABA_CQ_FRESHNESS_S", "2.5"))
        self.link_probe_socket = None
        self.probe_samples = defaultdict(lambda: deque(maxlen=1000))
        self.link_probe_last_seq: Dict[int, int] = {}

        # RSSI feedback: ns-3 -> Measurement VM -> Leader.
        self.rssi_feedback_port = int(os.getenv("AQABA_RSSI_LEADER_PORT", "5704"))
        self.rssi_socket = None
        self.latest_rssi: Dict[int, dict] = {}

        # UAV1 position -> Measurement VM -> ns-3.
        self.measurement_ip = os.getenv("AQABA_MEASUREMENT_IP", "192.168.0.129")
        self.position_port = int(os.getenv("AQABA_POSITION_PORT", "5701"))
        self.position_hz = float(os.getenv("AQABA_POSITION_HZ", "2"))
        self.position_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.leader_global_pos = None
        self.leader_local_pos = None
        self.leader_global_ros_ns = None
        self.leader_local_ros_ns = None

        # Raw Candidate -> Leader probe log.
        # Initialize this before _setup_link_probe_receiver(), which opens it at startup.
        self.link_probe_log_path = os.path.expanduser(
            os.getenv("AQABA_LINK_PROBE_LOG", "~/aqaba_link_probes_v23_probe_based_revised.csv")
        )

        self.operational_metrics_log = os.path.expanduser(
            os.getenv("AQABA_OPERATIONAL_METRICS_LOG", "~/aqaba_operational_metrics_v23_probe_based_revised.csv")
        )
        self._setup_link_probe_receiver()
        self._setup_rssi_receiver()

        # Selection is event-based (initial assignment / reassignment), not re-run every second.
        # Continuous 1 s telemetry can be added later for evaluation without changing ownership.
        self.selection_log_path = os.path.expanduser("~/mission_selection_v23_probe_based_revised.csv")
        self.selection_epoch_ns = self.now_ns()

        self.uav_status: Dict[int, dict] = {}
        self.status_received_ns: Dict[int, int] = {}
        self.uav_healthy_since_ns: Dict[int, int] = {}
        self.quarantined_uavs: Dict[int, dict] = {}

        # Mission-centred state and reverse lookup from executor to mission.
        self.active_missions: Dict[str, dict] = {}
        self.uav_assignments: Dict[int, str] = {}
        self.mission_counter = 0

        # Aqaba maritime case-study geometry
        self.shore_logistics = (29.471972, 34.976265)
        self.vessel_receiving = (29.473488, 34.965946)

        self.mission_pickups: Dict[str, Tuple[float, float]] = {
            "start_shore_to_vessel_delivery": self.shore_logistics,
            "start_vessel_to_shore_delivery": self.vessel_receiving,
            "start_port_surveillance": (29.471813, 34.975836),
        }
        self.mission_dropoffs: Dict[str, Tuple[float, float]] = {
            "start_shore_to_vessel_delivery": self.vessel_receiving,
            "start_vessel_to_shore_delivery": self.shore_logistics,
        }
        self.surveillance_waypoints = [
            (29.471813, 34.975836),
            (29.467573, 34.975021),
            (29.463126, 34.974077),
        ]

        qos_command = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        qos_request = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        qos_status = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
        )
        qos_events = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
        )

        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.create_subscription(VehicleGlobalPosition, "/px4_1/fmu/out/vehicle_global_position_v1", self.leader_global_cb, qos_px4)
        self.create_subscription(VehicleGlobalPosition, "/px4_1/fmu/out/vehicle_global_position", self.leader_global_cb, qos_px4)
        self.create_subscription(VehicleLocalPosition, "/px4_1/fmu/out/vehicle_local_position_v1", self.leader_local_cb, qos_px4)
        self.create_subscription(VehicleLocalPosition, "/px4_1/fmu/out/vehicle_local_position", self.leader_local_cb, qos_px4)

        self.assignment_publishers = {
            uid: self.create_publisher(String, f"/mission/uav{uid}_start", qos_command)
            for uid in self.EXECUTORS
        }
        self.selection_pub = self.create_publisher(String, "/swarm/mission_selection", qos_events)

        self.create_subscription(String, "/mission/request", self.mission_request_cb, qos_request)
        self.create_subscription(String, "/swarm/uav_status", self.uav_status_cb, qos_status)
        self.create_subscription(String, "/mission/status", self.mission_status_cb, qos_status)

        self.create_timer(1.0, self.monitor)
        self.create_timer(1.0, self.compute_and_log_operational_metrics)
        self.create_timer(1.0 / self.position_hz, self.send_leader_position)

        self.get_logger().warn(
            "Aqaba Leader allocator v23_experimental started; full B+P+CQ selection enabled; "
            "RSSI path is ns-3 -> Measurement VM -> Leader."
        )

    def _setup_link_probe_receiver(self) -> None:
        self.link_probe_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.link_probe_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.link_probe_socket.bind(("0.0.0.0", self.link_probe_port))
        self.link_probe_socket.setblocking(False)
        self.create_timer(0.02, self.poll_link_probes)
        if not os.path.exists(self.link_probe_log_path):
            try:
                with open(self.link_probe_log_path, "w", newline="") as f:
                    csv.writer(f).writerow([
                        "rx_unix_ns", "uav_id", "seq", "tx_unix_ns",
                        "one_way_delay_ms", "seq_gap", "source_ip", "source_port"
                    ])
            except OSError as exc:
                self.get_logger().warn(f"Could not initialize probe CSV: {exc}")
        self.get_logger().warn(
            f"v23_experimental link-probe receiver enabled on UDP/{self.link_probe_port}; "
            f"log={self.link_probe_log_path}; probes feed operational CQ."
        )

    def poll_link_probes(self) -> None:
        if self.link_probe_socket is None:
            return
        while True:
            try:
                payload, source = self.link_probe_socket.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError as exc:
                self.get_logger().warn(f"Link-probe receive error: {exc}")
                break
            rx_unix_ns = time.time_ns()
            try:
                data = json.loads(payload.decode("utf-8"))
                uid = int(data["uav_id"])
                seq = int(data["seq"])
                tx_unix_ns = int(data["tx_unix_ns"])
                if uid not in self.EXECUTORS:
                    continue
            except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError):
                continue
            previous = self.link_probe_last_seq.get(uid)
            seq_gap = 0 if previous is None else max(0, seq - previous - 1)
            if previous is None or seq > previous:
                self.link_probe_last_seq[uid] = seq
            delay_ms = max(0.0, (rx_unix_ns - tx_unix_ns) / 1e6)
            self.probe_samples[uid].append((rx_unix_ns, seq, delay_ms))
            try:
                with open(self.link_probe_log_path, "a", newline="") as f:
                    csv.writer(f).writerow([
                        rx_unix_ns, uid, seq, tx_unix_ns, f"{delay_ms:.6f}",
                        seq_gap, source[0], source[1]
                    ])
            except OSError as exc:
                self.get_logger().warn(f"Could not append probe CSV: {exc}")

    def _setup_rssi_receiver(self) -> None:
        self.rssi_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rssi_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rssi_socket.bind(("0.0.0.0", self.rssi_feedback_port))
        self.rssi_socket.setblocking(False)
        self.create_timer(0.02, self.poll_rssi_feedback)

    def poll_rssi_feedback(self) -> None:
        while True:
            try:
                payload, source = self.rssi_socket.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError as exc:
                self.get_logger().warn(f"RSSI feedback receive error: {exc}")
                break
            try:
                data = json.loads(payload.decode("utf-8"))
                if data.get("type") != "RSSI":
                    continue
                uid = int(data["uav_id"])
                rssi = float(data["rssi_dbm"])
                ns3_unix_ns = int(data["ns3_unix_ns"])
                if uid not in self.EXECUTORS or not math.isfinite(rssi):
                    continue
                self.latest_rssi[uid] = {
                    "rssi_dbm": rssi,
                    "ns3_unix_ns": ns3_unix_ns,
                    "leader_rx_unix_ns": time.time_ns(),
                    "samples": int(data.get("samples", 0)),
                    "source": source[0],
                }
            except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError):
                continue

    @staticmethod
    def normalize_coordinate(value: float) -> float:
        return value / 1e7 if abs(value) > 180.0 else value

    def leader_global_cb(self, msg) -> None:
        self.leader_global_pos = msg
        self.leader_global_ros_ns = self.now_ns()

    def leader_local_cb(self, msg) -> None:
        self.leader_local_pos = msg
        self.leader_local_ros_ns = self.now_ns()

    def send_leader_position(self) -> None:
        if self.leader_global_pos is None:
            return
        lat = self.normalize_coordinate(float(self.leader_global_pos.lat))
        lon = self.normalize_coordinate(float(self.leader_global_pos.lon))
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return
        alt_m = 5.0
        if self.leader_local_pos is not None and math.isfinite(float(self.leader_local_pos.z)):
            alt_m = max(0.0, -float(self.leader_local_pos.z))
        payload = {"type":"POSITION","uav_id":1,"unix_ns":time.time_ns(),
                   "lat":lat,"lon":lon,"alt_m":alt_m}
        try:
            self.position_socket.sendto(json.dumps(payload,separators=(",",":")).encode("utf-8"),
                                        (self.measurement_ip,self.position_port))
        except OSError as exc:
            self.get_logger().debug(f"Leader position export failed: {exc}")

    def operational_metrics_for(self, uid: int) -> dict:
        now = time.time_ns()
        cutoff = now - int(self.metric_window_s * 1e9)
        samples = [x for x in self.probe_samples[uid] if x[0] >= cutoff]
        unique = {seq: delay for _, seq, delay in samples}
        expected = max(1, int(round(self.link_probe_hz * self.metric_window_s)))
        pdr = min(1.0, len(unique) / expected)
        delays = list(unique.values())
        mean_delay = sum(delays) / len(delays) if delays else None
        # Mean absolute variation between consecutive received probe delays.
        variation = None
        if len(delays) >= 2:
            variation = sum(
                abs(delays[i] - delays[i - 1])
                for i in range(1, len(delays))
            ) / (len(delays) - 1)
        r = self.latest_rssi.get(uid)
        rssi = r.get("rssi_dbm") if r else None
        rssi_age = (now-r.get("leader_rx_unix_ns"))/1e9 if r else None
        ready = bool(delays) and rssi is not None and rssi_age is not None and rssi_age <= self.cq_freshness_s
        rscore = max(0.0,min(1.0,(rssi+92.0)/52.0)) if rssi is not None else None
        dscore = max(0.0,1.0-mean_delay/100.0) if mean_delay is not None else None
        jscore = max(0.0,1.0-(variation or 0.0)/25.0) if variation is not None else None
        cq = (0.40*pdr+0.15*rscore+0.25*dscore+0.20*jscore) if ready and variation is not None else None
        return {"ready":ready and cq is not None,"pdr":pdr,"rx":len(unique),"expected":expected,
                "delay_ms":mean_delay,"delay_variation_ms":variation,"rssi_dbm":rssi,
                "rssi_age_s":rssi_age,"rssi_score":rscore,"delay_score":dscore,
                "jitter_score":jscore,"cq":cq}

    def compute_and_log_operational_metrics(self) -> None:
        header=["unix_ns","uav_id","window_s","rx","expected","pdr","mean_owd_ms",
                "delay_variation_ms","rssi_dbm","rssi_age_s","rssi_score","delay_score",
                "jitter_score","cq","cq_ready"]
        write_header=not os.path.exists(self.operational_metrics_log)
        try:
            with open(self.operational_metrics_log,"a",newline="") as f:
                w=csv.DictWriter(f,fieldnames=header)
                if write_header: w.writeheader()
                now=time.time_ns()
                for uid in self.EXECUTORS:
                    m=self.operational_metrics_for(uid)
                    w.writerow({"unix_ns":now,"uav_id":uid,"window_s":self.metric_window_s,
                                "rx":m["rx"],"expected":m["expected"],"pdr":m["pdr"],
                                "mean_owd_ms":m["delay_ms"],"delay_variation_ms":m["delay_variation_ms"],
                                "rssi_dbm":m["rssi_dbm"],"rssi_age_s":m["rssi_age_s"],
                                "rssi_score":m["rssi_score"],"delay_score":m["delay_score"],
                                "jitter_score":m["jitter_score"],"cq":m["cq"],"cq_ready":m["ready"]})
        except OSError as exc:
            self.get_logger().warn(f"Could not write operational metrics CSV: {exc}")

    def now_ns(self) -> int:
        return int(self.get_clock().now().nanoseconds)

    def age_s(self, timestamp_ns: Optional[int]) -> Optional[float]:
        if timestamp_ns is None:
            return None
        return max(0.0, (self.now_ns() - timestamp_ns) / 1e9)

    def new_mission_id(self) -> str:
        self.mission_counter += 1
        return f"mission-{int(time.time())}-{self.mission_counter:04d}"

    def publish_event(self, event: str, **extra) -> None:
        payload = {"event": event, "timestamp_ns": self.now_ns()}
        payload.update(extra)
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.selection_pub.publish(msg)

    def uav_status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            uid = int(data["uav_id"])
        except (json.JSONDecodeError, KeyError, TypeError, ValueError) as exc:
            self.get_logger().warn(f"Invalid UAV status ignored: {exc}")
            return
        if uid not in self.EXECUTORS:
            return

        now = self.now_ns()
        self.uav_status[uid] = data
        self.status_received_ns[uid] = now
        # Reuse candidate status for mobility synchronization; no extra candidate stream.
        if data.get("global_position_valid") and data.get("local_position_valid"):
            try:
                lat, lon, alt = (float(data[k]) for k in ("lat", "lon", "alt_m"))
                if all(math.isfinite(v) for v in (lat, lon, alt)) and -90 <= lat <= 90 and -180 <= lon <= 180:
                    payload = {"type": "POSITION", "uav_id": uid,
                               "unix_ns": int(data["unix_timestamp_ns"]),
                               "lat": lat, "lon": lon, "alt_m": alt}
                    self.position_socket.sendto(json.dumps(payload).encode(), (self.measurement_ip, self.position_port))
            except (OSError, ValueError, TypeError, KeyError) as exc:
                self.get_logger().debug(f"Candidate position export failed: {exc}")

        healthy = bool(data.get("px4_healthy", False)) and bool(data.get("executor_healthy", True))
        if healthy:
            self.uav_healthy_since_ns.setdefault(uid, now)
        else:
            self.uav_healthy_since_ns.pop(uid, None)

    def mission_request_cb(self, msg: String) -> None:
        request = msg.data.strip()
        if request not in self.mission_pickups:
            self.get_logger().error(f"Unsupported mission request: {request}")
            self.publish_event("request_rejected_unknown_mission", request=request)
            return

        mission_id = self.new_mission_id()
        record = {
            "mission_id": mission_id,
            "request": request,
            "status": "PENDING_ASSIGNMENT",
            "assigned_uav": None,
            "attempt": 0,
            "continuation_count": 0,
            "failed_uavs": set(),
            "checkpoint": self.initial_checkpoint(request),
            "last_progress_ns": self.now_ns(),
            "last_assignment_ns": None,
            "acknowledged": False,
            "acknowledged_ns": None,
            "pending_command": None,
            "last_command_publish_ns": None,
            "assignment_retry_count": 0,
            "objective_completed": False,
            "next_retry_ns": self.now_ns(),
        }
        self.active_missions[mission_id] = record

        if not self.assign_mission(record, resume=False):
            record["status"] = "WAITING_FOR_EXECUTOR"
            self.get_logger().warn(f"{mission_id}: no eligible UAV yet; queued for retry")
            self.publish_event("mission_waiting_for_executor", mission_id=mission_id, request=request)

    def initial_checkpoint(self, request: str) -> dict:
        checkpoint = {
            "state": "NOT_STARTED",
            "mission_phase": "NOT_STARTED",
            "objective_completed": False,
            "pickup_completed": False,
            "dropoff_completed": False,
            "next_surveillance_waypoint_index": 0,
            "last_lat": None,
            "last_lon": None,
        }
        checkpoint["continuation_target"] = self.target_for_checkpoint(request, checkpoint)
        return checkpoint

    def mission_status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            mission_id = str(data.get("mission_id", ""))
            uid = int(data.get("uav_id", -1))
            event = str(data.get("event", ""))
        except (json.JSONDecodeError, TypeError, ValueError):
            return

        record = self.active_missions.get(mission_id)
        if record is None:
            return
        if uid != record.get("assigned_uav"):
            # Ignore delayed output from an executor that has already been replaced.
            return

        now = self.now_ns()
        if event in {"mission_accepted", "mission_resume_accepted", "mission_started", "mission_resumed"}:
            record["acknowledged"] = True
            record["acknowledged_ns"] = now
            record["pending_command"] = None
            record["last_command_publish_ns"] = None
            record["status"] = "RUNNING"
            record["last_progress_ns"] = now
            self.publish_event(event, mission_id=mission_id, request=record["request"], uav_id=uid)
            return

        if event == "mission_progress":
            checkpoint = data.get("checkpoint")
            if isinstance(checkpoint, dict):
                checkpoint["continuation_target"] = self.target_for_checkpoint(record["request"], checkpoint)
                record["checkpoint"] = checkpoint
                record["objective_completed"] = bool(checkpoint.get("objective_completed", False))
            record["last_progress_ns"] = now
            record["status"] = "RUNNING"
            return

        if event == "mission_objective_completed":
            record["objective_completed"] = True
            record["last_progress_ns"] = now
            if isinstance(data.get("checkpoint"), dict):
                record["checkpoint"] = data["checkpoint"]
            self.publish_event(event, mission_id=mission_id, request=record["request"], uav_id=uid)
            return

        if event == "mission_completed":
            record["status"] = "COMPLETED"
            record["objective_completed"] = True
            self.release_uav(uid)
            self.publish_event("mission_completed", mission_id=mission_id, request=record["request"], uav_id=uid,
                               continuation_count=record["continuation_count"])
            self.get_logger().warn(f"{mission_id} completed by UAV{uid}")
            self.active_missions.pop(mission_id, None)
            return

        if event.startswith("mission_rejected"):
            self.get_logger().error(f"{mission_id}: UAV{uid} rejected assignment ({event})")
            self.handle_failure(record, uid, f"executor_{event}")

    def log_selection_decision(self, record: dict, target: Tuple[float, float],
                               evaluations: dict, selected: Optional[int], resume: bool) -> None:
        checkpoint = record.get("checkpoint", {})
        phase = str(checkpoint.get("mission_phase", checkpoint.get("state", "UNKNOWN")))
        elapsed_s = max(0.0, (self.now_ns() - self.selection_epoch_ns) / 1e9)
        reason = "reassignment" if resume else "initial_selection"
        previous = record.get("previous_uav")

        self.get_logger().warn("=" * 118)
        self.get_logger().warn(
            f"MISSION UAV SELECTION | t={elapsed_s:.1f}s | mission={record['mission_id']} | "
            f"attempt={record.get('attempt', 0) + 1} | reason={reason} | previous_uav={previous} | "
            f"phase={phase} | target=({target[0]:.7f},{target[1]:.7f})"
        )
        self.get_logger().warn(
            "UAV  Eligible  Battery  Dist(m)  BScore  ProxScore  PDR    OWD(ms)  DVar(ms)  RSSI    RScore  DScore  JScore  CQ     Score   Result/Reason"
        )
        for uid in self.EXECUTORS:
            item = evaluations.get(str(uid), {})
            eligible = bool(item.get("eligible", False))
            def fmt(key, digits=3):
                value = item.get(key)
                return "-" if value is None else f"{float(value):.{digits}f}"
            result = "SELECTED" if selected == uid else ("candidate" if eligible else str(item.get("reason", "unknown")))
            self.get_logger().warn(
                f"UAV{uid:<2} {'YES' if eligible else 'NO ':<8} {fmt('battery'):<8} "
                f"{fmt('distance_to_continuation_target_m',1):<8} {fmt('battery_score'):<7} "
                f"{fmt('proximity_score'):<9} {fmt('pdr'):<6} {fmt('delay_ms',2):<8} "
                f"{fmt('delay_variation_ms',2):<9} {fmt('rssi_dbm',1):<7} "
                f"{fmt('rssi_score'):<7} {fmt('delay_score'):<7} {fmt('jitter_score'):<7} "
                f"{fmt('cq'):<6} {fmt('score'):<7} {result}"
            )

        header = [
            "decision_time_s", "mission_id", "attempt", "reason", "previous_uav",
            "mission_phase", "target_lat", "target_lon", "uav_id", "eligible",
            "eligibility_reason", "battery", "distance_m", "battery_score",
            "proximity_score", "pdr", "mean_owd_ms", "delay_variation_ms", "rssi_dbm",
            "cq", "cq_ready", "suitability_score", "selected"
        ]
        write_header = not os.path.exists(self.selection_log_path)
        try:
            with open(self.selection_log_path, "a", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=header)
                if write_header:
                    writer.writeheader()
                for uid in self.EXECUTORS:
                    item = evaluations.get(str(uid), {})
                    writer.writerow({
                        "decision_time_s": f"{elapsed_s:.3f}",
                        "mission_id": record["mission_id"],
                        "attempt": record.get("attempt", 0) + 1,
                        "reason": reason,
                        "previous_uav": previous,
                        "mission_phase": phase,
                        "target_lat": target[0],
                        "target_lon": target[1],
                        "uav_id": uid,
                        "eligible": bool(item.get("eligible", False)),
                        "eligibility_reason": item.get("reason", "unknown"),
                        "battery": item.get("battery"),
                        "distance_m": item.get("distance_to_continuation_target_m"),
                        "battery_score": item.get("battery_score"),
                        "proximity_score": item.get("proximity_score"),
                        "pdr": item.get("pdr"),
                        "mean_owd_ms": item.get("delay_ms"),
                        "delay_variation_ms": item.get("delay_variation_ms"),
                        "rssi_dbm": item.get("rssi_dbm"),
                        "cq": item.get("cq"),
                        "cq_ready": item.get("ready"),
                        "suitability_score": item.get("score"),
                        "selected": selected == uid,
                    })
        except OSError as exc:
            self.get_logger().warn(f"Could not write selection CSV {self.selection_log_path}: {exc}")
        self.get_logger().warn("=" * 118)

    def assign_mission(self, record: dict, resume: bool) -> bool:
        checkpoint = record["checkpoint"]
        target = self.target_for_checkpoint(record["request"], checkpoint)
        selected, evaluations = self.select_best_uav(target, record["failed_uavs"])
        self.log_selection_decision(record, target, evaluations, selected, resume)
        if selected is None:
            record["next_retry_ns"] = self.now_ns() + int(self.retry_period_s * 1e9)
            compact_reasons = {uid: item.get("reason", "unknown") for uid, item in evaluations.items()}
            self.get_logger().warn(
                f"{record['mission_id']}: no eligible UAV; reasons={compact_reasons}"
            )
            self.publish_event(
                "no_eligible_uav",
                mission_id=record["mission_id"],
                request=record["request"],
                candidate_evaluations=evaluations,
            )
            return False

        record["attempt"] += 1
        record["assigned_uav"] = selected
        record["status"] = "RESUME_ASSIGNED" if resume else "ASSIGNED"
        record["last_assignment_ns"] = self.now_ns()
        record["last_progress_ns"] = self.now_ns()
        record["acknowledged"] = False
        self.uav_assignments[selected] = record["mission_id"]

        command = {
            "command": "resume" if resume else "start",
            "mission_id": record["mission_id"],
            "request": record["request"],
            "attempt": record["attempt"],
            "previous_uav": record.get("previous_uav"),
            "checkpoint": checkpoint if resume else None,
            # Current implementation assumes logical/simulated payload transfer.
            "payload_transfer_policy": "simulated_logical_transfer",
            "allocator_boot_id": self.allocator_boot_id,
            "issued_unix_ns": time.time_ns(),
            "command_max_age_s": 15.0,
        }
        record["pending_command"] = command
        record["last_command_publish_ns"] = self.now_ns()
        record["assignment_retry_count"] = 1
        record["acknowledged_ns"] = None

        out = String()
        out.data = json.dumps(command, separators=(",", ":"))
        self.assignment_publishers[selected].publish(out)

        event = "mission_resume_assigned" if resume else "mission_assigned"
        self.publish_event(event, mission_id=record["mission_id"], request=record["request"],
                           selected_uav=selected, attempt=record["attempt"], checkpoint=checkpoint,
                           candidate_evaluations=evaluations)
        self.get_logger().warn(
            f"{record['mission_id']}: {'resume' if resume else 'start'} assigned to UAV{selected}, "
            f"attempt {record['attempt']}"
        )
        return True

    def republish_pending_assignment(self, record: dict) -> None:
        uid = record.get("assigned_uav")
        command = record.get("pending_command")
        if uid is None or not isinstance(command, dict) or uid not in self.assignment_publishers:
            return

        msg = String()
        msg.data = json.dumps(command, separators=(",", ":"))
        self.assignment_publishers[uid].publish(msg)
        record["last_command_publish_ns"] = self.now_ns()
        record["assignment_retry_count"] = int(record.get("assignment_retry_count", 0)) + 1
        self.get_logger().warn(
            f"{record['mission_id']}: repeated {command.get('command')} command to UAV{uid}; "
            f"retry={record['assignment_retry_count']}"
        )

    def select_best_uav(self, target: Tuple[float, float], failed_uavs: Set[int]):
        best_uid = None
        best_score = -1.0
        details = {}
        for uid in self.EXECUTORS:
            result = self.evaluate_uav(uid, target, failed_uavs)
            details[str(uid)] = result
            if not result["eligible"]:
                continue
            score = float(result["score"])
            if score > best_score or (math.isclose(score, best_score, abs_tol=1e-9) and (best_uid is None or uid < best_uid)):
                best_uid = uid
                best_score = score
        return best_uid, details

    def evaluate_uav(self, uid: int, target: Tuple[float, float], failed_uavs: Set[int]) -> dict:
        if uid in failed_uavs:
            return {"eligible": False, "reason": "failed_for_this_mission"}
        if uid in self.uav_assignments:
            return {"eligible": False, "reason": "already_assigned", "mission_id": self.uav_assignments[uid]}
        if uid in self.quarantined_uavs:
            return {"eligible": False, "reason": "quarantined", **self.quarantined_uavs[uid]}

        status = self.uav_status.get(uid)
        age = self.age_s(self.status_received_ns.get(uid))
        if status is None or age is None:
            return {"eligible": False, "reason": "no_status"}
        if age > self.status_timeout_s:
            return {"eligible": False, "reason": "stale_status", "status_age_s": age}
        if not bool(status.get("available", False)):
            return {"eligible": False, "reason": "executor_unavailable", "state": status.get("state"),
                    "rejection_reasons": status.get("eligibility_rejection_reasons", [])}
        if not bool(status.get("px4_healthy", False)):
            return {"eligible": False, "reason": "px4_unhealthy"}

        try:
            battery = float(status["battery"])
            lat = float(status["lat"])
            lon = float(status["lon"])
        except (KeyError, TypeError, ValueError):
            return {"eligible": False, "reason": "invalid_status_values"}
        if not all(math.isfinite(v) for v in (battery, lat, lon)):
            return {"eligible": False, "reason": "non_finite_status_values"}
        if battery < self.minimum_battery:
            return {"eligible": False, "reason": "battery_below_minimum", "battery": battery}

        distance = haversine_distance_m(lat, lon, target[0], target[1])
        battery_score = max(0.0, min(1.0, battery))
        proximity_score = 1.0 / (1.0 + distance / self.proximity_scale_m)
        metrics = self.operational_metrics_for(uid)
        if not metrics["ready"]:
            return {"eligible": False, "reason": "cq_not_ready_or_stale", "battery": battery,
                    "distance_to_continuation_target_m": distance, "battery_score": battery_score,
                    "proximity_score": proximity_score, **metrics}
        cq = float(metrics["cq"])
        score = self.battery_weight * battery_score + self.proximity_weight * proximity_score + self.cq_weight * cq
        return {"eligible": True, "reason": "eligible", "battery": battery,
                "distance_to_continuation_target_m": distance, "battery_score": battery_score,
                "proximity_score": proximity_score, "cq": cq, "score": score,
                "target_lat": target[0], "target_lon": target[1], **metrics}

    def target_for_checkpoint(self, request: str, checkpoint: dict) -> Tuple[float, float]:
        """Return the point used for proximity ranking at the current continuation phase.

        Initial/forward execution ranks against the next operational objective.
        Once the mission objective is complete or the saved state is RETURN_HOME,
        ranking is against the common Aqaba home/origin (shore logistics point).
        """
        state = str(checkpoint.get("mission_phase", checkpoint.get("state", "NOT_STARTED")))
        objective_completed = bool(checkpoint.get("objective_completed", False))

        if objective_completed or state == "RETURN_HOME":
            return self.shore_logistics

        if request == "start_port_surveillance":
            index = int(checkpoint.get("next_surveillance_waypoint_index", 0))
            if index >= len(self.surveillance_waypoints):
                return self.shore_logistics
            index = max(0, index)
            return self.surveillance_waypoints[index]

        if request in self.mission_dropoffs and (
            bool(checkpoint.get("pickup_completed", False))
            or state in {"GO_DROPOFF", "WAIT_DROPOFF"}
        ):
            return self.mission_dropoffs[request]

        return self.mission_pickups[request]

    def monitor(self) -> None:
        now = self.now_ns()
        self.recover_quarantined_uavs(now)

        for mission_id, record in list(self.active_missions.items()):
            status = record["status"]
            if status in {"WAITING_FOR_EXECUTOR", "WAITING_FOR_REPLACEMENT"}:
                if now >= record["next_retry_ns"]:
                    resume = record["continuation_count"] > 0
                    if not self.assign_mission(record, resume=resume):
                        record["next_retry_ns"] = now + int(self.retry_period_s * 1e9)
                continue

            uid = record.get("assigned_uav")
            if uid is None:
                continue

            if not record.get("acknowledged", False):
                assignment_age = self.age_s(record.get("last_assignment_ns"))
                publish_age = self.age_s(record.get("last_command_publish_ns"))
                retries = int(record.get("assignment_retry_count", 0))

                if publish_age is None or publish_age >= self.assignment_retry_period_s:
                    if retries < self.maximum_assignment_retries:
                        self.republish_pending_assignment(record)
                        retries = int(record.get("assignment_retry_count", 0))

                if (assignment_age is not None
                        and assignment_age >= self.assignment_ack_timeout_s
                        and retries >= self.maximum_assignment_retries):
                    self.handle_failure(record, uid, "assignment_ack_timeout")
                continue

            status_age = self.age_s(self.status_received_ns.get(uid))
            progress_age = self.age_s(record.get("last_progress_ns"))
            ustatus = self.uav_status.get(uid, {})
            px4_healthy = bool(ustatus.get("px4_healthy", False))

            if status_age is None or status_age > self.active_failure_timeout_s:
                self.handle_failure(record, uid, "executor_unreachable")
            elif not px4_healthy and status_age <= self.active_failure_timeout_s:
                self.handle_failure(record, uid, "px4_telemetry_failure")
            elif isinstance(ustatus.get("battery"), (int, float)) and ustatus["battery"] < self.continuation_battery:
                self.handle_failure(record, uid, "battery_below_continuation_threshold")
            elif progress_age is not None and progress_age > self.progress_timeout_s:
                acknowledged_age = self.age_s(record.get("acknowledged_ns"))
                if acknowledged_age is not None and acknowledged_age > self.resume_start_grace_s:
                    self.handle_failure(record, uid, "mission_progress_timeout")

    def handle_failure(self, record: dict, failed_uid: int, reason: str) -> None:
        # Avoid duplicate handling if monitor sees multiple failure conditions in one cycle.
        if record.get("assigned_uav") != failed_uid:
            return

        mission_id = record["mission_id"]
        checkpoint = record.get("checkpoint", {})
        objective_completed = bool(record.get("objective_completed", False) or checkpoint.get("objective_completed", False))

        self.release_uav(failed_uid)
        permanent_failure_reasons = {
            "executor_unreachable",
            "px4_telemetry_failure",
            "mission_progress_timeout",
            "battery_below_continuation_threshold",
        }
        if reason in permanent_failure_reasons:
            record["failed_uavs"].add(failed_uid)
        record["previous_uav"] = failed_uid
        record["assigned_uav"] = None
        record["acknowledged"] = False
        record["acknowledged_ns"] = None
        record["pending_command"] = None
        record["last_command_publish_ns"] = None
        record["assignment_retry_count"] = 0
        self.quarantined_uavs[failed_uid] = {"reason": reason, "since_ns": self.now_ns()}

        self.publish_event("active_uav_failed", mission_id=mission_id, request=record["request"],
                           failed_uav=failed_uid, reason=reason, checkpoint=checkpoint)
        self.get_logger().error(f"{mission_id}: UAV{failed_uid} failed ({reason})")

        # v23_experimental: failure recovery also applies after the objective is complete.
        # A replacement therefore continues the RETURN_HOME leg instead of terminating
        # the mission record or repeating the operational objective.
        if objective_completed:
            checkpoint["objective_completed"] = True
            checkpoint["state"] = "RETURN_HOME"
            checkpoint["mission_phase"] = "RETURN_HOME"
            checkpoint["continuation_target"] = self.shore_logistics
            record["checkpoint"] = checkpoint

        record["continuation_count"] += 1
        if record["continuation_count"] > self.maximum_continuation_attempts:
            record["status"] = "FAILED_NO_REPLACEMENT"
            self.publish_event("mission_failed_max_continuations", mission_id=mission_id,
                               request=record["request"], failed_uavs=sorted(record["failed_uavs"]),
                               checkpoint=checkpoint)
            self.active_missions.pop(mission_id, None)
            return

        record["status"] = "WAITING_FOR_REPLACEMENT"
        record["next_retry_ns"] = self.now_ns()
        if not self.assign_mission(record, resume=True):
            record["status"] = "WAITING_FOR_REPLACEMENT"
            record["next_retry_ns"] = self.now_ns() + int(self.retry_period_s * 1e9)
            self.publish_event("mission_waiting_for_replacement", mission_id=mission_id,
                               request=record["request"], checkpoint=checkpoint,
                               failed_uavs=sorted(record["failed_uavs"]))

    def release_uav(self, uid: int) -> None:
        self.uav_assignments.pop(uid, None)

    def recover_quarantined_uavs(self, now: int) -> None:
        for uid in list(self.quarantined_uavs):
            status = self.uav_status.get(uid)
            status_age = self.age_s(self.status_received_ns.get(uid))
            healthy_since = self.uav_healthy_since_ns.get(uid)
            if status is None or status_age is None or status_age > self.status_timeout_s or healthy_since is None:
                continue
            stable_s = max(0.0, (now - healthy_since) / 1e9)
            if bool(status.get("available", False)) and bool(status.get("px4_healthy", False)) and stable_s >= self.recovery_stabilization_s:
                quarantine_info = self.quarantined_uavs.pop(uid, {})
                reason = str(quarantine_info.get("reason", ""))
                if reason == "assignment_ack_timeout":
                    for record in self.active_missions.values():
                        record.get("failed_uavs", set()).discard(uid)
                self.get_logger().warn(
                    f"UAV{uid} recovered and removed from quarantine; previous_reason={reason}"
                )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LeaderMissionAllocatorAqabaV23Experimental()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.link_probe_socket is not None:
            node.link_probe_socket.close()
        if node.rssi_socket is not None:
            node.rssi_socket.close()
        node.position_socket.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
