"""Opt-in MQTT bench controls. Assessment command codec remains diagnostic-only."""
import time

BLOCK_REASONS = (
    "assessment firmware loaded: flash firmware/robocar_mqtt_bench.uf2",
    "application tasks not ready", "robot Wi-Fi/MQTT link not ready",
    "IMU invalid, uncalibrated or stale", "impact latch active",
    "encoders invalid or uncalibrated", "ultrasonic acquisition disabled",
    "forward range invalid or stale", "forward range is below the movement clearance",
    "robot must be stopped", "motion/navigation task data stale",
    "line task data stale", "GP21 held or motion fault: check the robot",
    "diagnostic scan is in progress")


def readiness_message(state, now, heartbeat_topic="the configured heartbeat topic"):
    if not state.connected: return "Connect the GUI to the broker first."
    if state.robot_status(now) != "ONLINE": return state.heartbeat_problem(now, heartbeat_topic)
    if state.received_at is None or now-state.received_at > .5:
        age = "no new packet" if state.received_at is None else f"last packet {now-state.received_at:.1f} s old"
        return (f"Robot telemetry is stale ({age}); manual testing requires updates at 500 ms or faster. "
                "Use 200 ms telemetry; if already set, inspect Wi-Fi/broker delivery and Network logs.")
    data = state.data
    if data.get("source") != "pico": return "Manual controls require a real Pico, not simulated data."
    if data.get("nav_state") == 15:
        return "Local body scan: GP20 starts one run per restart; GP21 stops. Keep the turning area clear and the head centred."
    if data.get("nav_state") in (12, 13, 14):
        if data["nav_state"] == 14:
            return "Line test ended. Restart the robot for another run. MQTT driving is disabled."
        return "Local line-test image: GP20 starts one five-second run; GP21 stops. MQTT driving is disabled."
    if "manual_test_enabled" not in data and data.get("nav_state") not in (9,10,11):
        return "Older firmware: flash the updated robocar_mqtt_bench.uf2."
    if data.get("manual_test_enabled") == 0:
        return BLOCK_REASONS[0] + "; GP20 starts autonomy in that image."
    if "manual_result_sequence" not in data:
        return "This firmware cannot report command acceptance. Flash the matching robocar_mqtt_bench.uf2."
    if data.get("telemetry_period_ms", 200) > 250:
        return "Set the robot's telemetry period to 200 ms before driving."
    blockers = data.get("start_blockers",0)
    reasons = [reason for bit,reason in enumerate(BLOCK_REASONS) if blockers & (1 << bit)]
    if blockers & (1 << 8) and data.get("distance") is not None:
        reasons = [reason + f" (last robot report: {data['distance']} cm)" if reason == BLOCK_REASONS[8] else reason
                   for reason in reasons]
    if reasons: return "Cannot enable manual test: " + "; ".join(reasons) + "."
    if data.get("nav_state") in (10,11):
        return "Robot still reports an armed session. Press STOP or GP21, then click START / ENABLE again."
    return "Ready. Lift the wheels for the first test, then click START / ENABLE."


OPERATIONS = ("STOP", "ARM", "HOLD", "FORWARD", "BACKWARD", "LEFT", "RIGHT")
MANUAL_WHEEL_TARGETS = {"HOLD": (0, 0), "FORWARD": (10, 10), "BACKWARD": (-10, -10),
                        "LEFT": (6, -6), "RIGHT": (-6, 6)}

MANUAL_RESULT_REASONS = (
    "Robot accepted the command.",
    "Malformed binary command; use the matching dashboard and firmware.",
    "Robot boot/session changed. Wait for live telemetry and enable again.",
    "Command arrived too late or its robot-time estimate is invalid; check telemetry delay and use 200 ms updates.",
    "Robot refused remote arming. Check IMU readiness and flash the updated bench firmware if using an older image.",
    "Duplicate or old command sequence was rejected. Stop and start a new session.",
    "Robot safety hold is active. Release GP21 if held, wait for the stop to settle, and check sensor readiness.",
    "A required sensor or robot connection is unhealthy; inspect readiness and sensor ages.",
    "Robot command lease expired. Click START / ENABLE after the robot stops.",
    "Robot is not armed. Click START / ENABLE.",
    "Robot must be stopped before arming; wait for stopped-wheel acknowledgement.",
    "Assessment firmware rejects MQTT driving; flash robocar_mqtt_bench.uf2 for manual tests.",
    "Pico Wi-Fi link dropped. Wait for it to reconnect, then enable again.",
    "Pico lost its connection to the MQTT broker. Wait for live robot data, then enable again.",
    "Physical GP21 stop. Release GP21 and explicitly enable again when ready.",
    "Close-range stop at 15 cm or less. Clear the front before moving forward or turning.",
)


def manual_result_message(code, blockers=0):
    """Translate a firmware acknowledgement, not a claim of physical motion."""
    if type(code) is not int or not 0 <= code < len(MANUAL_RESULT_REASONS):
        return "Unknown robot command outcome; inspect the Commands log and matching firmware version."
    message = MANUAL_RESULT_REASONS[code]
    if code in (6, 7) and type(blockers) is int:
        reasons = [reason for bit, reason in enumerate(BLOCK_REASONS) if blockers & (1 << bit)]
        if reasons:
            message += " Current blockers: " + "; ".join(reasons) + "."
    return message


def encode_manual(operation, session, sequence, uptime_ms):
    if operation not in OPERATIONS:
        raise ValueError("Unknown manual operation")
    for value, maximum in ((session, 0xffffffff), (sequence, 0xffff), (uptime_ms, 0xffffffff)):
        if type(value) is not int or not 0 <= value <= maximum:
            raise ValueError("Manual command field outside range")
    if not session:
        raise ValueError("A current Pico boot session is required")
    word = 3 | OPERATIONS.index(operation) << 2 | session << 5 | sequence << 37 | uptime_ms << 53
    return word.to_bytes(11, "little")


def decode_manual(packet):
    if len(packet) != 11 or packet[-1] & 0xe0:
        raise ValueError("Invalid manual command length/padding")
    word = int.from_bytes(packet, "little")
    operation = (word >> 2) & 7
    if word & 3 != 3 or operation >= len(OPERATIONS) or not (word >> 5) & 0xffffffff:
        raise ValueError("Invalid manual opcode/session")
    return dict(operation=OPERATIONS[operation], session=(word >> 5) & 0xffffffff,
                sequence=(word >> 37) & 0xffff, uptime_ms=(word >> 53) & 0xffffffff)


class ManualSession:
    """UI state only. Firmware independently enforces local enable/leases/gates."""
    def __init__(self):
        self.sequence = 0
        self.session = None
        self.active = False
        self.arm_pending = False
        self.direction = "HOLD"

    @staticmethod
    def capable(state, now):
        return (state.connected and state.robot_status(now) == "ONLINE" and
                state.received_at is not None and now-state.received_at <= .5 and
                state.data.get("source") == "pico" and state.data.get("manual_test_enabled") == 1 and
                "manual_result_sequence" in state.data and
                state.data.get("telemetry_period_ms", 200) <= 250 and
                state.data.get("nav_state") in (0, 9, 10, 11))

    @classmethod
    def can_arm(cls, state, now):
        return (cls.capable(state, now) and state.data.get("nav_state") in (0, 9) and
                not state.data.get("start_blockers", 0))

    def packet(self, operation, state, now=None):
        now = time.monotonic() if now is None else now
        data = state.data
        if operation != "STOP" and not self.capable(state, now):
            raise ValueError("Fresh data from the manual bench firmware is required")
        session = data.get("session_id", 0)
        if not session or state.received_at is None:
            raise ValueError("No current Pico session")
        uptime = (data["uptime_ms"] + max(0, int((now-state.received_at)*1000))) & 0xffffffff
        packet = encode_manual(operation, session, self.sequence, uptime)
        self.sequence = (self.sequence+1) & 0xffff
        return packet

    def reset(self):
        self.active = self.arm_pending = False
        self.direction = "HOLD"
        self.session = None
