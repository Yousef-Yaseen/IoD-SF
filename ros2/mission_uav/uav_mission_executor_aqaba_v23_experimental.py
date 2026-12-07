#!/usr/bin/env python3

# ============================================================
# Framework: IoD-SF
# Case Study: Aqaba Maritime Logistics and Autonomous UAV Operations
# Version: 1.0
# Author: Yousef A. Yaseen
# Email: y.yaseen@ju.edu.jo
#
# Description:
# Implements autonomous mission execution, UAV status
# reporting, and communication probing for candidate UAVs
# within the IoD-SF framework.
# ============================================================

import argparse
import json
import math
import time
import os
import socket
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String
from px4_msgs.msg import (
    BatteryStatus,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleGlobalPosition,
    VehicleLocalPosition,
)


def geodetic_to_enu_m(lat_deg: float, lon_deg: float, lat0_deg: float, lon0_deg: float):
    radius_m = 6_378_137.0
    lat0 = math.radians(lat0_deg)
    dlat = math.radians(lat_deg - lat0_deg)
    dlon = math.radians(lon_deg - lon0_deg)
    return radius_m * dlon * math.cos(lat0), radius_m * dlat


def enu_to_ned(east: float, north: float, up: float):
    return north, east, -up


def enu_offset_to_geodetic(east: float, north: float, lat0: float, lon0: float):
    radius_m = 6_378_137.0
    lat = lat0 + math.degrees(north / radius_m)
    lon = lon0 + math.degrees(east / (radius_m * math.cos(math.radians(lat0))))
    return lat, lon


class UavMissionExecutorAqabaV23Experimental(Node):
    IDLE_STATES = {"WAIT_MISSION", "HOLD_HOME_READY"}
    DELIVERY_REQUESTS = {
        "start_shore_to_vessel_delivery",
        "start_vessel_to_shore_delivery",
    }

    def __init__(self, uav_id: int) -> None:
        super().__init__(f"uav_mission_executor_aqaba_uav{uav_id}_v23_experimental")
        if uav_id not in (2, 3, 4, 5):
            raise ValueError("v23 executor IDs are 2, 3, 4, and 5")

        self.uav_id = uav_id
        self.ns = f"/px4_{uav_id}"
        self.sysid = uav_id + 1

        self.rate_hz = 30.0
        self.dt = 1.0 / self.rate_hz
        self.altitude_m = 5.0
        self.acceptance_m = 5.0
        self.resume_entry_acceptance_m = 6.0
        self.pickup_hold_seconds = 30.0
        self.dropoff_hold_seconds = 30.0
        self.command_max_age_s = 15.0

        # v23_experimental communication-awareness plane.
        # Candidate -> Leader probes provide operational PDR/OWD/delay-variation.
        self.link_probe_target = os.getenv("AQABA_LEADER_IP", "10.0.0.11")
        self.link_probe_port = int(os.getenv("AQABA_LINK_PROBE_PORT", "5600"))
        self.link_probe_hz = float(os.getenv("AQABA_LINK_PROBE_HZ", "5"))
        self.link_probe_seq = 0
        self.link_probe_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # Candidate position is already carried in /swarm/uav_status.
        # v23_experimental enhanced removes the duplicate Candidate->Measurement
        # position UDP stream; the Leader relays current status positions to ns-3.

        # Aqaba maritime case-study geometry
        self.shore_logistics = (29.471972, 34.976265)
        self.vessel_receiving = (29.473488, 34.965946)
        self.surveillance_waypoints_global = [
            (29.471813, 34.975836),
            (29.467573, 34.975021),
            (29.463126, 34.974077),
        ]

        self.state = "WAIT_MISSION"
        self.resume_state: Optional[str] = None
        self.active_request: Optional[str] = None
        self.mission_id: Optional[str] = None
        self.attempt = 0
        self.previous_uav = None
        self.is_resume = False

        self.home_local: Optional[Tuple[float, float, float]] = None
        self.local_pos = None
        self.global_pos = None
        self.ref_lat = None
        self.ref_lon = None
        self.battery_remaining = None
        self.battery_voltage_v = None
        self.last_local_ns = None
        self.last_global_ns = None
        self.last_battery_ns = None
        self.local_topic_source = None
        self.global_topic_source = None
        self.battery_topic_source = None

        self.pickup_global = None
        self.dropoff_global = None
        self.pickup_local = None
        self.dropoff_local = None
        self.surveillance_waypoints_local = []
        self.next_surveillance_waypoint_index = 0

        self.resume_entry_local = None

        self.pickup_completed = False
        self.dropoff_completed = False
        self.objective_completed = False
        self.pickup_hold_start_ns = None
        self.dropoff_hold_start_ns = None
        self.initial_counter = 0

        qos_px4 = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_command = QoSProfile(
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

        self.offboard_pub = self.create_publisher(OffboardControlMode, f"{self.ns}/fmu/in/offboard_control_mode", qos_px4)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, f"{self.ns}/fmu/in/trajectory_setpoint", qos_px4)
        self.command_pub = self.create_publisher(VehicleCommand, f"{self.ns}/fmu/in/vehicle_command", qos_px4)
        self.status_pub = self.create_publisher(String, "/swarm/uav_status", qos_status)
        self.mission_status_pub = self.create_publisher(String, "/mission/status", qos_status)

        self.create_subscription(VehicleLocalPosition, f"{self.ns}/fmu/out/vehicle_local_position_v1",
                                 lambda m: self.local_cb(m, "vehicle_local_position_v1"), qos_px4)
        self.create_subscription(VehicleLocalPosition, f"{self.ns}/fmu/out/vehicle_local_position",
                                 lambda m: self.local_cb(m, "vehicle_local_position"), qos_px4)
        self.create_subscription(VehicleGlobalPosition, f"{self.ns}/fmu/out/vehicle_global_position_v1",
                                 lambda m: self.global_cb(m, "vehicle_global_position_v1"), qos_px4)
        self.create_subscription(VehicleGlobalPosition, f"{self.ns}/fmu/out/vehicle_global_position",
                                 lambda m: self.global_cb(m, "vehicle_global_position"), qos_px4)
        self.create_subscription(BatteryStatus, f"{self.ns}/fmu/out/battery_status_v1",
                                 lambda m: self.battery_cb(m, "battery_status_v1"), qos_px4)
        self.create_subscription(BatteryStatus, f"{self.ns}/fmu/out/battery_status",
                                 lambda m: self.battery_cb(m, "battery_status"), qos_px4)
        self.create_subscription(String, f"/mission/uav{uav_id}_start", self.mission_command_cb, qos_command)

        self.create_timer(self.dt, self.control_loop)
        self.create_timer(0.5, self.publish_uav_status)
        self.create_timer(0.5, self.publish_progress)
        if self.link_probe_hz <= 0.0:
            raise ValueError("AQABA_LINK_PROBE_HZ must be > 0")
        self.create_timer(1.0 / self.link_probe_hz, self.send_link_probe)

        self.get_logger().warn(
            f"UAV{uav_id} Aqaba executor v23 started; namespace={self.ns}; target_system={self.sysid}; "
            f"topic=/mission/uav{uav_id}_start"
        )

    def send_link_probe(self) -> None:
        if self.link_probe_socket is None:
            return
        self.link_probe_seq += 1
        payload = {
            "mode": "operational",
            "uav_id": self.uav_id,
            "seq": self.link_probe_seq,
            "tx_unix_ns": time.time_ns(),
        }
        try:
            self.link_probe_socket.sendto(
                json.dumps(payload, separators=(",", ":")).encode("utf-8"),
                (self.link_probe_target, self.link_probe_port),
            )
        except OSError as exc:
            # Operational measurement traffic must never terminate mission execution.
            self.get_logger().debug(f"Operational link probe send failed: {exc}")


    def now_ns(self) -> int:
        return int(self.get_clock().now().nanoseconds)

    def now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    @staticmethod
    def normalize_coordinate(value: float) -> float:
        return value / 1e7 if abs(value) > 180.0 else value

    def age_s(self, timestamp_ns):
        if timestamp_ns is None:
            return None
        return max(0.0, (self.now_ns() - timestamp_ns) / 1e9)

    def local_cb(self, msg, source: str) -> None:
        self.local_pos = msg
        self.last_local_ns = self.now_ns()
        if self.local_topic_source != source:
            self.local_topic_source = source
            self.get_logger().info(f"Using {self.ns}/fmu/out/{source}")

        if self.home_local is None:
            self.home_local = (float(msg.x), float(msg.y), -self.altitude_m)
            raw_lat = float(msg.ref_lat)
            raw_lon = float(msg.ref_lon)
            if raw_lat == 0.0 and raw_lon == 0.0:
                self.ref_lat, self.ref_lon = 47.397742, 8.545594
                self.get_logger().warn("PX4 reference is zero; default SITL origin used")
            else:
                self.ref_lat = self.normalize_coordinate(raw_lat)
                self.ref_lon = self.normalize_coordinate(raw_lon)
            self.get_logger().info(f"Home={self.home_local}; ref=({self.ref_lat:.7f},{self.ref_lon:.7f})")

    def global_cb(self, msg, source: str) -> None:
        self.global_pos = msg
        self.last_global_ns = self.now_ns()
        if self.global_topic_source != source:
            self.global_topic_source = source
            self.get_logger().info(f"Using {self.ns}/fmu/out/{source}")

    def battery_cb(self, msg, source: str) -> None:
        remaining = float(msg.remaining)
        voltage = float(msg.voltage_v)
        if math.isfinite(remaining):
            self.battery_remaining = max(0.0, min(1.0, remaining))
        if math.isfinite(voltage):
            self.battery_voltage_v = voltage
        self.last_battery_ns = self.now_ns()
        if self.battery_topic_source != source:
            self.battery_topic_source = source
            self.get_logger().info(f"Using {self.ns}/fmu/out/{source}")

    def local_position_valid(self) -> bool:
        age = self.age_s(self.last_local_ns)
        return self.local_pos is not None and age is not None and age <= 2.0 and all(
            math.isfinite(float(v)) for v in (self.local_pos.x, self.local_pos.y, self.local_pos.z)
        )

    def current_global_coordinates(self):
        if self.global_pos is None:
            return None, None
        return self.normalize_coordinate(float(self.global_pos.lat)), self.normalize_coordinate(float(self.global_pos.lon))

    def global_position_valid(self) -> bool:
        age = self.age_s(self.last_global_ns)
        lat, lon = self.current_global_coordinates()
        return age is not None and age <= 2.0 and lat is not None and lon is not None and -90 <= lat <= 90 and -180 <= lon <= 180

    def battery_valid(self) -> bool:
        age = self.age_s(self.last_battery_ns)
        return self.battery_remaining is not None and age is not None and age <= 3.0

    def px4_healthy(self) -> bool:
        return self.local_position_valid() and self.global_position_valid() and self.battery_valid()

    def eligibility_rejection_reasons(self):
        reasons = []
        if self.state not in self.IDLE_STATES:
            reasons.append(f"state_not_idle:{self.state}")
        if not self.local_position_valid():
            reasons.append("local_position_invalid_or_stale")
        if not self.global_position_valid():
            reasons.append("global_position_invalid_or_stale")
        if not self.battery_valid():
            reasons.append("battery_invalid_or_stale")
        return reasons

    def publish_uav_status(self) -> None:
        lat, lon = self.current_global_coordinates()
        reasons = self.eligibility_rejection_reasons()
        altitude_m = None
        if self.local_position_valid():
            altitude_m = max(0.0, -float(self.local_pos.z))
        payload = {
            "uav_id": self.uav_id,
            "state": self.state,
            "mission_id": self.mission_id,
            "active_request": self.active_request,
            "available": len(reasons) == 0,
            "eligibility_rejection_reasons": reasons,
            "executor_healthy": True,
            "px4_healthy": self.px4_healthy(),
            "battery": self.battery_remaining,
            "battery_voltage_v": self.battery_voltage_v,
            "lat": lat,
            "lon": lon,
            "alt_m": altitude_m,
            "local_position_valid": self.local_position_valid(),
            "global_position_valid": self.global_position_valid(),
            "battery_valid": self.battery_valid(),
            "local_position_age_s": self.age_s(self.last_local_ns),
            "global_position_age_s": self.age_s(self.last_global_ns),
            "battery_age_s": self.age_s(self.last_battery_ns),
            "local_topic_source": self.local_topic_source,
            "global_topic_source": self.global_topic_source,
            "battery_topic_source": self.battery_topic_source,
            "timestamp_ns": self.now_ns(),
            "unix_timestamp_ns": time.time_ns(),
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.status_pub.publish(msg)

    def publish_mission_event(self, event: str, **extra) -> None:
        payload = {
            "event": event,
            "uav_id": self.uav_id,
            "mission_id": self.mission_id,
            "request": self.active_request,
            "attempt": self.attempt,
            "state": self.state,
            "timestamp_ns": self.now_ns(),
        }
        payload.update(extra)
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.mission_status_pub.publish(msg)

    def mission_command_cb(self, msg: String) -> None:
        try:
            command = json.loads(msg.data)
        except json.JSONDecodeError:
            # Compatibility: reject old plain commands explicitly rather than silently mis-handle them.
            self.get_logger().error("v23_experimental expects a JSON command from leader_mission_allocator_aqaba_v23_experimental")
            return

        action = str(command.get("command", ""))
        incoming_mission_id = str(command.get("mission_id", ""))
        incoming_attempt = int(command.get("attempt", 1))

        issued_unix_ns = command.get("issued_unix_ns")
        max_age_s = float(command.get("command_max_age_s", self.command_max_age_s))
        if issued_unix_ns is not None:
            try:
                command_age_s = max(0.0, (time.time_ns() - int(issued_unix_ns)) / 1e9)
            except (TypeError, ValueError):
                self.get_logger().error("Rejected command with invalid issued_unix_ns")
                return
            if command_age_s > max_age_s:
                self.get_logger().warn(
                    f"Rejected stale mission command {incoming_mission_id}; age={command_age_s:.2f}s"
                )
                return

        # Retransmitted commands are acknowledged again but never restart an active mission.
        if (self.mission_id is not None
                and incoming_mission_id == self.mission_id
                and incoming_attempt == self.attempt):
            event = "mission_resume_accepted" if action == "resume" else "mission_accepted"
            self.publish_mission_event(
                event, duplicate_command=True, checkpoint=self.build_checkpoint()
            )
            self.get_logger().warn(
                f"UAV{self.uav_id}: duplicate {action} command for {incoming_mission_id}, "
                f"attempt {incoming_attempt}; acknowledgement repeated"
            )
            return

        if action not in {"start", "resume"}:
            self.get_logger().error(f"Unknown command action: {action}")
            return
        if self.state not in self.IDLE_STATES:
            old_id = self.mission_id
            self.publish_mission_event(
                "mission_rejected_busy", requested_command=command, current_mission_id=old_id
            )
            return
        if not self.px4_healthy() or self.home_local is None:
            # Temporarily expose incoming identity so the leader can associate the rejection.
            self.mission_id = incoming_mission_id
            self.active_request = str(command.get("request", ""))
            self.attempt = incoming_attempt
            self.publish_mission_event("mission_rejected_px4_unhealthy", requested_command=command)
            self.clear_mission()
            return

        request = str(command.get("request", ""))
        mission_id = incoming_mission_id
        if not mission_id or not self.configure_mission(request):
            self.publish_mission_event("mission_rejected_unknown", requested_command=command)
            return

        self.mission_id = mission_id
        self.active_request = request
        self.attempt = int(command.get("attempt", 1))
        self.previous_uav = command.get("previous_uav")
        self.is_resume = action == "resume"
        self.initial_counter = 0

        if self.is_resume:
            checkpoint = command.get("checkpoint")
            if not isinstance(checkpoint, dict):
                self.publish_mission_event("mission_rejected_missing_checkpoint")
                self.clear_mission()
                return
            if not self.restore_checkpoint(checkpoint):
                self.publish_mission_event("mission_rejected_invalid_checkpoint")
                self.clear_mission()
                return
            self.state = "PREPARE_RESUME_OFFBOARD"
            self.publish_mission_event("mission_resume_accepted", checkpoint=self.build_checkpoint())
        else:
            self.reset_progress()
            self.state = "PREPARE_OFFBOARD"
            self.publish_mission_event("mission_accepted", checkpoint=self.build_checkpoint())

        self.get_logger().warn(f"UAV{self.uav_id} accepted {action} for {mission_id}: {request}")

    def configure_mission(self, request: str) -> bool:
        self.pickup_global = None
        self.dropoff_global = None
        self.surveillance_waypoints_local = []

        delivery_map = {
            "start_shore_to_vessel_delivery": (self.shore_logistics, self.vessel_receiving),
            "start_vessel_to_shore_delivery": (self.vessel_receiving, self.shore_logistics),
        }
        if request in delivery_map:
            self.pickup_global, self.dropoff_global = delivery_map[request]
            self.pickup_local = self.global_to_local(*self.pickup_global, self.altitude_m)
            self.dropoff_local = self.global_to_local(*self.dropoff_global, self.altitude_m)
            return True

        if request == "start_port_surveillance":
            self.surveillance_waypoints_local = [
                self.global_to_local(lat, lon, self.altitude_m)
                for lat, lon in self.surveillance_waypoints_global
            ]
            return True
        return False

    def reset_progress(self) -> None:
        self.pickup_completed = False
        self.dropoff_completed = False
        self.objective_completed = False
        self.next_surveillance_waypoint_index = 0
        self.pickup_hold_start_ns = None
        self.dropoff_hold_start_ns = None
        self.resume_state = None
        self.resume_entry_local = None

    def restore_checkpoint(self, checkpoint: dict) -> bool:
        try:
            old_state = str(checkpoint.get("mission_phase", checkpoint.get("state", "NOT_STARTED")))
            self.pickup_completed = bool(checkpoint.get("pickup_completed", False))
            self.dropoff_completed = bool(checkpoint.get("dropoff_completed", False))
            self.objective_completed = bool(checkpoint.get("objective_completed", False))
            self.next_surveillance_waypoint_index = int(
                checkpoint.get("next_surveillance_waypoint_index", 0)
            )
            last_lat = checkpoint.get("last_lat")
            last_lon = checkpoint.get("last_lon")
        except (TypeError, ValueError):
            return False

        # Direction-aware recovery: an already completed objective or an explicit
        # RETURN_HOME checkpoint must never restart delivery/surveillance.
        if self.objective_completed or old_state == "RETURN_HOME":
            self.objective_completed = True
            self.resume_state = "RETURN_HOME"
        elif self.active_request == "start_port_surveillance":
            # len(waypoints) is a valid value: it means all patrol waypoints are done.
            self.next_surveillance_waypoint_index = max(
                0, min(self.next_surveillance_waypoint_index, len(self.surveillance_waypoints_local))
            )
            if self.next_surveillance_waypoint_index >= len(self.surveillance_waypoints_local):
                self.objective_completed = True
                self.resume_state = "RETURN_HOME"
            else:
                self.resume_state = "PORT_SURVEILLANCE"
        elif self.active_request in self.DELIVERY_REQUESTS:
            if self.dropoff_completed:
                self.objective_completed = True
                self.resume_state = "RETURN_HOME"
            elif self.pickup_completed or old_state in {"GO_DROPOFF", "WAIT_DROPOFF"}:
                self.pickup_completed = True
                self.resume_state = "GO_DROPOFF"
            else:
                self.resume_state = "GO_PICKUP"
        else:
            return False

        # First fly to the last valid location of the failed UAV when available.
        try:
            if last_lat is not None and last_lon is not None:
                last_lat = float(last_lat)
                last_lon = float(last_lon)
                if math.isfinite(last_lat) and math.isfinite(last_lon):
                    self.resume_entry_local = self.global_to_local(
                        last_lat, last_lon, self.altitude_m
                    )
        except (TypeError, ValueError, RuntimeError):
            self.resume_entry_local = None

        # If the last location is unavailable, fall back to the correct next target.
        if self.resume_entry_local is None:
            if self.resume_state == "RETURN_HOME":
                self.resume_entry_local = self.home_local
            elif self.resume_state == "PORT_SURVEILLANCE":
                self.resume_entry_local = self.surveillance_waypoints_local[
                    self.next_surveillance_waypoint_index
                ]
            elif self.resume_state == "GO_DROPOFF":
                self.resume_entry_local = self.dropoff_local
            else:
                self.resume_entry_local = self.pickup_local

        self.get_logger().warn(
            f"UAV{self.uav_id} restoring checkpoint: old_state={old_state}, "
            f"objective_completed={self.objective_completed}, pickup_completed={self.pickup_completed}, "
            f"dropoff_completed={self.dropoff_completed}, next_surveillance_wp={self.next_surveillance_waypoint_index}, "
            f"resume_state={self.resume_state}, last=({last_lat},{last_lon})"
        )
        return self.resume_entry_local is not None

    def build_checkpoint(self) -> dict:
        lat, lon = self.current_global_coordinates()
        checkpoint = {
            "state": self.state,
            "mission_phase": self.state,
            "objective_completed": self.objective_completed,
            "pickup_completed": self.pickup_completed,
            "dropoff_completed": self.dropoff_completed,
            "next_surveillance_waypoint_index": self.next_surveillance_waypoint_index,
            "last_lat": lat,
            "last_lon": lon,
        }
        if self.state == "RETURN_HOME" or self.objective_completed:
            checkpoint["continuation_target"] = {"type": "HOME"}
        elif self.state in {"GO_DROPOFF", "WAIT_DROPOFF"}:
            checkpoint["continuation_target"] = {"type": "DROPOFF", "lat": self.dropoff_global[0] if self.dropoff_global else None, "lon": self.dropoff_global[1] if self.dropoff_global else None}
        elif self.state == "PORT_SURVEILLANCE":
            checkpoint["continuation_target"] = {"type": "SURVEILLANCE_WAYPOINT", "index": self.next_surveillance_waypoint_index}
        else:
            checkpoint["continuation_target"] = {"type": "PICKUP", "lat": self.pickup_global[0] if self.pickup_global else None, "lon": self.pickup_global[1] if self.pickup_global else None}
        if self.pickup_global:
            checkpoint["pickup_lat"], checkpoint["pickup_lon"] = self.pickup_global
        if self.dropoff_global:
            checkpoint["dropoff_lat"], checkpoint["dropoff_lon"] = self.dropoff_global
        return checkpoint

    def publish_progress(self) -> None:
        if self.mission_id is None or self.state in self.IDLE_STATES:
            return
        self.publish_mission_event("mission_progress", checkpoint=self.build_checkpoint())

    def global_to_local(self, lat: float, lon: float, alt: float):
        if self.ref_lat is None or self.ref_lon is None:
            raise RuntimeError("Local reference unavailable")
        east, north = geodetic_to_enu_m(lat, lon, self.ref_lat, self.ref_lon)
        return enu_to_ned(east, north, alt)


    def publish_offboard(self) -> None:
        msg = OffboardControlMode()
        msg.timestamp = self.now_us()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        self.offboard_pub.publish(msg)

    def publish_setpoint(self, target) -> None:
        msg = TrajectorySetpoint()
        msg.timestamp = self.now_us()
        msg.position = [float(target[0]), float(target[1]), float(target[2])]
        msg.velocity = [float("nan")] * 3
        msg.acceleration = [float("nan")] * 3
        msg.jerk = [float("nan")] * 3
        msg.yaw = float("nan")
        msg.yawspeed = float("nan")
        self.setpoint_pub.publish(msg)

    def send_vehicle_command(self, command: int, param1=0.0, param2=0.0) -> None:
        msg = VehicleCommand()
        msg.timestamp = self.now_us()
        msg.command = int(command)
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = self.sysid
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def set_offboard_and_arm(self) -> None:
        self.send_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
        self.send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0)

    def distance_to(self, target) -> float:
        if self.local_pos is None or target is None:
            return float("inf")
        return math.sqrt((float(self.local_pos.x) - target[0]) ** 2 +
                         (float(self.local_pos.y) - target[1]) ** 2 +
                         (float(self.local_pos.z) - target[2]) ** 2)

    def control_loop(self) -> None:
        if not self.local_position_valid():
            return
        if self.state == "WAIT_MISSION":
            return
        if self.state == "HOLD_HOME_READY":
            self.publish_offboard()
            self.publish_setpoint(self.home_local)
            return

        if self.state in {"PREPARE_OFFBOARD", "PREPARE_RESUME_OFFBOARD"}:
            self.publish_offboard()
            target = self.resume_entry_local if self.state == "PREPARE_RESUME_OFFBOARD" else self.home_local
            self.publish_setpoint(target)
            self.initial_counter += 1
            if self.initial_counter >= 40:
                self.set_offboard_and_arm()
                if self.state == "PREPARE_RESUME_OFFBOARD":
                    self.state = "GO_TO_RESUME_ENTRY"
                    self.publish_mission_event("mission_resumed", resume_state=self.resume_state, checkpoint=self.build_checkpoint())
                else:
                    if self.active_request == "start_port_surveillance":
                        self.state = "PORT_SURVEILLANCE"
                    else:
                        self.state = "GO_PICKUP"
                    self.publish_mission_event("mission_started", checkpoint=self.build_checkpoint())
            return

        self.publish_offboard()

        if self.state == "GO_TO_RESUME_ENTRY":
            self.publish_setpoint(self.resume_entry_local)
            if self.distance_to(self.resume_entry_local) <= self.resume_entry_acceptance_m:
                self.state = self.resume_state
                if self.state == "WAIT_PICKUP":
                    self.pickup_hold_start_ns = self.now_ns()
                elif self.state == "WAIT_DROPOFF":
                    self.dropoff_hold_start_ns = self.now_ns()
                self.publish_mission_event("resume_entry_reached", checkpoint=self.build_checkpoint())
            return

        if self.state == "GO_PICKUP":
            self.publish_setpoint(self.pickup_local)
            if self.distance_to(self.pickup_local) <= self.acceptance_m:
                self.pickup_hold_start_ns = self.now_ns()
                self.state = "WAIT_PICKUP"
                self.publish_mission_event("arrived_pickup", checkpoint=self.build_checkpoint())
            return

        if self.state == "WAIT_PICKUP":
            self.publish_setpoint(self.pickup_local)
            if (self.now_ns() - self.pickup_hold_start_ns) / 1e9 >= self.pickup_hold_seconds:
                self.pickup_completed = True
                self.state = "GO_DROPOFF"
                self.publish_mission_event("pickup_completed", checkpoint=self.build_checkpoint())
            return

        if self.state == "GO_DROPOFF":
            self.publish_setpoint(self.dropoff_local)
            if self.distance_to(self.dropoff_local) <= self.acceptance_m:
                self.dropoff_hold_start_ns = self.now_ns()
                self.state = "WAIT_DROPOFF"
                self.publish_mission_event("arrived_dropoff", checkpoint=self.build_checkpoint())
            return

        if self.state == "WAIT_DROPOFF":
            self.publish_setpoint(self.dropoff_local)
            if (self.now_ns() - self.dropoff_hold_start_ns) / 1e9 >= self.dropoff_hold_seconds:
                self.dropoff_completed = True
                self.objective_completed = True
                self.state = "RETURN_HOME"
                self.publish_mission_event("mission_objective_completed", checkpoint=self.build_checkpoint())
            return

        if self.state == "PORT_SURVEILLANCE":
            if self.next_surveillance_waypoint_index >= len(self.surveillance_waypoints_local):
                self.objective_completed = True
                self.state = "RETURN_HOME"
                self.publish_mission_event("mission_objective_completed", checkpoint=self.build_checkpoint())
                return
            target = self.surveillance_waypoints_local[self.next_surveillance_waypoint_index]
            self.publish_setpoint(target)
            if self.distance_to(target) <= self.acceptance_m:
                self.next_surveillance_waypoint_index += 1
                self.publish_mission_event("surveillance_waypoint_completed", checkpoint=self.build_checkpoint())
            return

        if self.state == "RETURN_HOME":
            self.publish_setpoint(self.home_local)
            if self.distance_to(self.home_local) <= 3.0:
                finished_id = self.mission_id
                finished_request = self.active_request
                checkpoint = self.build_checkpoint()
                self.publish_mission_event("mission_completed", checkpoint=checkpoint)
                self.get_logger().warn(f"UAV{self.uav_id} completed {finished_id}: {finished_request}")
                self.clear_mission()
                self.state = "HOLD_HOME_READY"

    def clear_mission(self) -> None:
        self.mission_id = None
        self.active_request = None
        self.attempt = 0
        self.previous_uav = None
        self.is_resume = False
        self.resume_state = None
        self.resume_entry_local = None
        self.pickup_global = None
        self.dropoff_global = None
        self.pickup_local = None
        self.dropoff_local = None
        self.surveillance_waypoints_local = []
        self.reset_progress()
        self.initial_counter = 0


def main() -> None:
    parser = argparse.ArgumentParser(description="Aqaba maritime UAV mission executor v23_experimental")
    parser.add_argument("--uav_id", type=int, required=True, choices=[2, 3, 4, 5])
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = UavMissionExecutorAqabaV23Experimental(args.uav_id)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.link_probe_socket.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
