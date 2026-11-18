"""Desktop profiles, shared binary codec and monotonic liveness state.

The firmware repository owns the wire schema. JSON is used only for PC profiles,
never for MQTT application messages. Secret values are not profile fields.
"""
import ipaddress
import importlib.util
import json
import os
import uuid
from dataclasses import asdict, dataclass
from pathlib import Path
import paho.mqtt.client as mqtt

FIRMWARE_ROOT = Path(__file__).resolve().parents[1]
_wire_spec = importlib.util.spec_from_file_location("csc16_robot_protocol", FIRMWARE_ROOT / "robot_protocol.py")
wire = importlib.util.module_from_spec(_wire_spec)
_wire_spec.loader.exec_module(wire)
_debug_spec = importlib.util.spec_from_file_location("csc16_debug_protocol", FIRMWARE_ROOT / "debug_protocol.py")
debug_wire = importlib.util.module_from_spec(_debug_spec)
_debug_spec.loader.exec_module(debug_wire)

SYMBOLS = wire.SYMBOLS
ACTIONS = wire.ACTIONS
encode_mapping = wire.encode_mapping


def ascii_field(value, name, maximum, *, required=False):
    if (not isinstance(value, str) or len(value.encode("utf-8")) > maximum
            or any(ord(c) < 32 or ord(c) > 126 for c in value)
            or (required and not value)):
        raise ValueError(f"{name} must contain printable ASCII, at most {maximum} bytes")
    return value


@dataclass
class Settings:
    host: str = "127.0.0.1"
    port: int = 1883
    username: str = ""
    telemetry_topic: str = "robot/telemetry"
    heartbeat_topic: str = "robot/heartbeat"
    command_topic: str = "robot/command"
    wifi_ssid: str = ""
    wifi_auth: int = 1
    tls: bool = False
    ca_file: str = ""

    def validate(self):
        ascii_field(self.host, "Broker host", 127, required=True)
        if "://" in self.host or any(c.isspace() for c in self.host):
            raise ValueError("Broker host must be an IPv4 address or DNS name, without a URL scheme")
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError("Port must be 1-65535")
        ascii_field(self.username, "MQTT username", 63)
        topics = (self.telemetry_topic, self.heartbeat_topic, self.command_topic)
        for topic in topics:
            ascii_field(topic, "MQTT topic", 47, required=True)
            if any(c in topic for c in "+#"):
                raise ValueError("Use literal MQTT topics without + or # wildcards")
        if len(set(topics)) != 3:
            raise ValueError("Telemetry, heartbeat and command topics must differ")
        ascii_field(self.wifi_ssid, "Wi-Fi SSID", 32)
        if type(self.wifi_auth) is not int or self.wifi_auth not in (0, 1):
            raise ValueError("Wi-Fi security must be Open or WPA2 personal")
        if type(self.tls) is not bool or not isinstance(self.ca_file, str):
            raise ValueError("Invalid TLS settings")
        return self

    def validate_robot(self):
        self.validate()
        if self.tls:
            raise ValueError("The Pico firmware currently supports MQTT TCP, not TLS")
        if self.host.lower() == "localhost":
            raise ValueError("Use the broker laptop's LAN IPv4 address or reachable DNS name for the Pico")
        try:
            address = ipaddress.ip_address(self.host)
        except ValueError:
            address = None
        if address is not None and (address.version != 4 or address.is_loopback or address.is_unspecified):
            raise ValueError("The Pico needs the broker's reachable LAN IPv4 address")
        if not self.wifi_ssid:
            raise ValueError("Enter the robot Wi-Fi SSID before applying a profile")
        return self

    @classmethod
    def load(cls, path):
        values = json.loads(Path(path).read_text(encoding="utf-8-sig"))
        if not isinstance(values, dict):
            raise ValueError("Profile must be a JSON object")
        if any(key in values for key in ("password", "wifi_password", "mqtt_password")):
            raise ValueError("Passwords must not be stored in a shared profile; enter them at runtime")
        try:
            return cls(**values).validate()
        except TypeError as exc:
            raise ValueError("Profile contains an unsupported setting") from exc

    def save(self, path):
        self.validate()
        Path(path).write_text(json.dumps(asdict(self), indent=2) + "\n", encoding="utf-8")


def new_client(settings, role, password=None):
    settings.validate()
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                         client_id=f"csc16-{role}-{uuid.uuid4().hex[:10]}",
                         protocol=mqtt.MQTTv311)
    client.max_queued_messages_set(20)
    client.reconnect_delay_set(1, 4)
    if settings.username:
        client.username_pw_set(settings.username, password if password is not None
                              else os.getenv("ROBOT_MQTT_PASSWORD", ""))
    if settings.tls:
        client.tls_set(ca_certs=settings.ca_file or None)
    return client


def decode(payload, kind):
    if not isinstance(payload, (bytes, bytearray)) or len(payload) > 512:
        raise ValueError("Invalid or oversized binary payload")
    decoders = {"telemetry": wire.decode_telemetry,
                "heartbeat": getattr(wire, "decode_heartbeat", None),
                "command": getattr(wire, "decode_command", None)}
    decoder = decoders.get(kind)
    if decoder is None:
        raise ValueError("Unsupported binary message type")
    data = decoder(bytes(payload))
    if not isinstance(data, dict):
        raise ValueError("Decoder must return named fields")
    return data


def encode_command(name, value_ms=None):
    allowed = (
        "REQUEST_STATUS",
        "REQUEST_SCAN",
        "SET_TELEMETRY_RATE",
        "SET_AUTO_SCAN",
        "CALIBRATE_IMU",
        "ARM_START",
        "DISARM_STOP",
        "MAP",
    )
    if name not in allowed:
        raise ValueError("Unsupported command")
    if name == "SET_TELEMETRY_RATE":
        if type(value_ms) is not int or not 100 <= value_ms <= 10000:
            raise ValueError("Telemetry interval must be 100-10000 ms")
        return wire.encode_command(name, value_ms)
    if name == "SET_AUTO_SCAN":
        if (not isinstance(value_ms, dict) or set(value_ms) != {"enabled", "period_ms"} or
                type(value_ms["enabled"]) is not bool or type(value_ms["period_ms"]) is not int or
                not 1000 <= value_ms["period_ms"] <= 60000 or value_ms["period_ms"] % 500):
            raise ValueError("Auto scan requires an enable flag and a 1–60 s interval in 0.5 s steps")
        return wire.encode_command(name, value_ms)
    if name == "MAP":
        if not isinstance(value_ms, dict) or set(value_ms) != {"code", "action"}:
            raise ValueError("MAP requires code and action")
        return wire.encode_mapping(value_ms["code"], value_ms["action"])
    return wire.encode_command(name)

FAULT_NAMES = ((0, "Motor stall"), (1, "Encoder"), (2, "IMU"),
               (3, "No echo"), (4, "Wi-Fi loss"))


def fault_labels(mask):
    if mask is None:
        return "Unknown"
    names = [name for bit, name in FAULT_NAMES if mask & (1 << bit)]
    return ", ".join(names) if names else "No reported faults"


class TelemetryState:
    """Retained, duplicate and old packets cannot refresh a robot's liveness."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.connected = False
        self.connected_at = None
        self.heartbeat_at = None
        self.heartbeat_status = None
        self.heartbeat_sequence = None
        self.received_at = None
        self.data = {}
        self.sequence = None
        self.session = None
        self.retired_sessions = []
        self.missing = 0
        self.out_of_order = 0
        self.retained = 0
        self.reboots = 0
        self.message_counts = {kind: dict(accepted=0, retained=0, old=0)
                               for kind in ("telemetry", "heartbeat")}

    def connection_changed(self, connected, now):
        self.connected = bool(connected)
        self.connected_at = now if connected else None
        self.heartbeat_at = self.heartbeat_status = self.heartbeat_sequence = None
        # A long network outage can span more than half a 16-bit sequence
        # window. Re-establish the live baseline after each clean reconnect.
        if connected:
            self.sequence = None
            # Keep last values available for display, but a heartbeat alone must
            # not make pre-reconnect telemetry eligible for manual commands.
            self.received_at = None

    def _session(self, session):
        if session is None or session in self.retired_sessions:
            return False
        if session != self.session:
            if self.session is not None:
                self.retired_sessions.append(self.session)
                self.retired_sessions = self.retired_sessions[-8:]
                self.reboots += 1
            self.session = session
            self.sequence = self.heartbeat_sequence = None
            self.heartbeat_at = self.heartbeat_status = None
            self.received_at = None
            self.data = {}
        return True

    def receive(self, kind, data, now, retained=False):
        counts = self.message_counts[kind]
        if retained:
            self.retained += 1
            counts["retained"] += 1
            return False
        session = data.get("session_id", data.get("session"))
        if not self._session(session):
            self.out_of_order += 1
            counts["old"] += 1
            return False
        if kind == "heartbeat":
            # A broker LWT is prepared before the first sequence exists. It can
            # conservatively mark the current session offline, never online.
            if data.get("status") == "offline":
                self.heartbeat_at, self.heartbeat_status = now, "offline"
                counts["accepted"] += 1
                return True
            seq = data.get("sequence")
            if seq is not None and self.heartbeat_sequence is not None:
                delta = (seq - self.heartbeat_sequence) & 0xFFFF
                if delta == 0 or delta >= 0x8000:
                    self.out_of_order += 1
                    counts["old"] += 1
                    return False
            self.heartbeat_sequence = seq
            self.heartbeat_at = now
            self.heartbeat_status = data.get("status", "online" if data.get("online") else "offline")
            counts["accepted"] += 1
            return True
        seq = data["sequence"]
        if self.sequence is not None:
            delta = (seq - self.sequence) & 0xFFFF
            if delta == 0 or delta >= 0x8000:
                self.out_of_order += 1
                counts["old"] += 1
                return False
            self.missing += delta - 1
        self.sequence, self.data, self.received_at = seq, data, now
        counts["accepted"] += 1
        return True

    def topic_diagnostics(self, now):
        """Local receive evidence; broker connection is not robot liveness."""
        return dict(session_id=self.session, heartbeat_status=self.robot_status(now),
                    heartbeat_age_s=None if self.heartbeat_at is None else max(0, now-self.heartbeat_at),
                    telemetry_age_s=None if self.received_at is None else max(0, now-self.received_at),
                    telemetry_sequence=self.sequence, heartbeat_sequence=self.heartbeat_sequence,
                    messages={kind: dict(counts) for kind, counts in self.message_counts.items()})

    def heartbeat_problem(self, now, topic="the configured heartbeat topic"):
        if not self.connected:
            return "Connect the GUI to the broker first."
        if self.robot_status(now) == "ONLINE":
            return None
        if self.heartbeat_at is not None:
            if self.heartbeat_status == "offline":
                return "Robot reported OFFLINE through its broker last will; wait for a new live heartbeat."
            return (f"Robot heartbeat expired ({max(0, now-self.heartbeat_at):.1f} s old) on {topic}; "
                    "check robot Wi-Fi and broker connectivity. Driving stays disabled.")
        live_full = self.received_at is not None and now-self.received_at <= .5
        prefix = "Live telemetry is arriving, but no" if live_full else "No"
        message = (f"{prefix} live heartbeat has arrived for the current robot boot on {topic}. "
                   "Check matching PC/robot heartbeat topics and broker subscription permissions.")
        counts = self.message_counts["heartbeat"]
        if counts["retained"] or counts["old"]:
            message += f" Ignored heartbeats: {counts['retained']} retained, {counts['old']} old/duplicate."
        return message

    def telemetry_fresh(self, now):
        if not self.connected or self.received_at is None:
            return False
        interval = self.data.get("telemetry_period_ms", 200)
        return now - self.received_at < max(3.0, 3 * interval / 1000)

    def robot_status(self, now):
        if not self.connected:
            return "UNKNOWN"
        if self.heartbeat_at is None:
            return "OFFLINE" if self.connected_at is not None and now - self.connected_at >= 3 else "UNKNOWN"
        return "ONLINE" if self.heartbeat_status == "online" and now - self.heartbeat_at < 3 else "OFFLINE"
