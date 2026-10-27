"""Opt-in MQTT bench controls. Assessment command codec remains diagnostic-only."""
import time

OPERATIONS = ("STOP", "ARM", "HOLD", "FORWARD", "BACKWARD", "LEFT", "RIGHT")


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
                state.data.get("source") == "pico" and state.data.get("nav_state") in (9, 10, 11))

    def packet(self, operation, state, now=None):
        now = time.monotonic() if now is None else now
        data = state.data
        if operation != "STOP" and not self.capable(state, now):
            raise ValueError("Fresh, locally enabled manual-test firmware is required")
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
