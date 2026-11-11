"""Adaptive obstacle bypass status for the dashboard.

The mission firmware reports the bypass on the existing ``command_outcome``
diagnostic (opcode 3, outcome 3): the operation selects the item and the
16-bit sequence field carries its value (app_program/avoid_logic.h). This
module decodes those items and words them so that a value measured by a
sensor, an estimate and an unavailable result cannot be confused. Display
only: nothing here sends a command or grants the robot permission to move.
"""

STATES = ("IDLE", "ASSESS", "SCAN", "PLAN", "REVERSE", "TURN_OUT", "LATERAL", "TURN_AHEAD", "PEEK_AHEAD",
          "ALONG", "TURN_IN", "PEEK_IN", "TURN_BACK", "CROSS", "LINE_CREEP", "TURN_ALIGN", "LINE_VERIFY",
          "LINE_SEARCH", "DONE", "FAILED")
STATE_TEXT = (
    "Idle", "Stopped · checking the obstacle is still there", "Stopped · head scan (coarse, then fine)",
    "Stopped · choosing a route", "Short reverse · too close to turn", "Turning to face sideways",
    "Sideways step", "Turning to the original heading", "Stopped · looking past the obstacle",
    "Driving alongside the obstacle", "Turning to face the line", "Stopped · checking the obstacle has ended",
    "Not past it yet · turning to go on", "Driving back to the line", "Creeping onto the line",
    "Turning onto the line", "Stopped · verifying the line", "Searching for the line (bounded)",
    "Done · line following resumed", "STOPPED")
PLANS = ("—", "Continue · obstacle gone", "Stop", "Bypass on the LEFT", "Bypass on the RIGHT", "Reverse a little and rescan")
GUARDS = ("normal mission gate", "no motion (looking)", "turn on the spot only", "bounded forward step", "short reverse only")
REASONS = (
    "", "Obstacle gone · continued along the line", "Line reacquired · handed back to line following",
    "First side blocked or too wide · trying the other side",
    "No confident sonar data at the obstacle", "Too close to turn and the reverse limit is used up",
    "No side with enough room for the car", "Obstacle wider than the sideways limit",
    "Obstacle longer than the travel limit", "Too many looks without a clear route",
    "No valid forward range for a leg", "The way back to the line is blocked",
    "Turn timed out or ended off heading", "Motion fault (stall, blocked or wheels not stopping)",
    "Sonar / servo gave no reading", "Line not found within the bounded search",
    "Bypass time limit reached", "Mission stopped during the bypass (GP21 / watchdog)")
STOP_REASONS = frozenset(range(4, 18))
SIDE_EVIDENCE = ("not observed", "obstacle echo to the head's travel limit · beyond unknown",
                 "quiet beyond the echo · tentative", "farther surface beyond the echo", "BLOCKED · second object close")
CONFIDENCE = ("none", "low", "medium", "high")
PEEK_CLASS = ("unresolved · treated as blocked", "blocked", "clear")
PEEK_KIND = ("", "lane past the obstacle", "way back to the line", "space on that side")
OPERATIONS = {33: "state", 34: "reason", 35: "closest", 36: "width", 37: "sides", 38: "lateral",
              39: "along", 57: "edge", 58: "end", 59: "peek"}
UNAVAILABLE = "— unavailable"
STALE_SECONDS = 6.0


def decode_item(operation, value):
    """Fields carried by one status item; raises ValueError for anything else."""
    if operation not in OPERATIONS or type(value) is not int or not 0 <= value <= 0xffff:
        raise ValueError("Not a bypass status item")
    name = OPERATIONS[operation]
    if name == "state":
        fields = dict(state=value & 31, side=(value >> 5) & 3, plan=(value >> 7) & 7,
                      guard=(value >> 10) & 7, confidence=(value >> 13) & 3)
        if fields["state"] >= len(STATES) or fields["plan"] >= len(PLANS) or fields["guard"] >= len(GUARDS) \
                or fields["side"] > 2 or value >> 15:
            raise ValueError("Bypass state out of range")
        return fields
    if name == "reason":
        fields = dict(reason=value & 31, event_seq=(value >> 5) & 255, line_early=(value >> 13) & 1)
        if fields["reason"] >= len(REASONS) or value >> 14:
            raise ValueError("Bypass reason out of range")
        return fields
    if name == "closest":
        fields = dict(closest_cm=value & 511, closest_deg=(value >> 9) * 5)
        if fields["closest_cm"] > 400 or fields["closest_deg"] > 180:
            raise ValueError("Bypass closest return out of range")
        return fields
    if name == "width":
        fields = dict(width_state=value & 3, width_max_cm=(value >> 2) & 1023)
        if fields["width_state"] > 1 or fields["width_max_cm"] > 800 or value >> 12:
            raise ValueError("Bypass width out of range")
        return fields
    if name == "sides":
        fields = dict(left=value & 7, right=(value >> 3) & 7)
        if max(fields.values()) >= len(SIDE_EVIDENCE) or value >> 6:
            raise ValueError("Bypass side evidence out of range")
        return fields
    if name in ("lateral", "along"):
        if value > 4000:
            raise ValueError("Bypass position out of range")
        return {name + "_mm": value - 2000}
    if name in ("edge", "end"):
        return {name + "_lo_cm": value & 255, name + "_hi_cm": value >> 8}
    fields = dict(peek_cm=value & 511, peek_class=(value >> 9) & 3, peek_kind=(value >> 11) & 3)
    if fields["peek_cm"] > 400 or fields["peek_class"] > 2 or value >> 13:
        raise ValueError("Bypass look out of range")
    return fields


def is_status(diagnostic):
    fields = diagnostic.get("fields", {})
    return (diagnostic.get("event") == "command_outcome" and fields.get("opcode") == 3 and
            fields.get("outcome") == 3 and fields.get("operation") in OPERATIONS)


class BypassStatus:
    """Latest bypass report of one robot session."""

    def __init__(self):
        self.session = None
        self.fields = {}
        self.updated = None

    def ingest(self, diagnostic, received):
        """Returns the names of fields that changed (empty for other diagnostics)."""
        if not is_status(diagnostic):
            return ()
        item = diagnostic["fields"]
        try:
            decoded = decode_item(item["operation"], item["command_sequence"])
        except ValueError:
            return ()
        if diagnostic.get("session_id") != self.session:
            self.session, self.fields = diagnostic.get("session_id"), {}
        changed = tuple(key for key, value in decoded.items() if self.fields.get(key) != value)
        self.fields.update(decoded)
        self.updated = received
        return changed

    @property
    def active(self):
        return self.fields.get("state", 0) not in (0, 18, 19)

    def stale(self, now):
        return self.updated is None or (self.active and now - self.updated > STALE_SECONDS)

    def summary(self):
        """One line for the log when the state or reason changes."""
        f = self.fields
        text = STATE_TEXT[f.get("state", 0)]
        if f.get("side"):
            text += " · " + ("left" if f["side"] == 1 else "right") + " side"
        if f.get("reason"):
            text += " · " + REASONS[f["reason"]]
        return text

    def display(self, name, now, session=None):
        """(text, tooltip) for one dashboard cell."""
        f = self.fields
        if self.updated is None or (session is not None and self.session not in (None, session)):
            return UNAVAILABLE, "No bypass report from this robot session yet (mission firmware, after an obstacle stop)."
        stale = " · report stale" if self.stale(now) else ""
        if name == "bypass_state":
            return STATE_TEXT[f.get("state", 0)] + stale, "Navigation-owned state. Motion allowed now: " + GUARDS[f.get("guard", 0)] + "."
        if name == "bypass_decision":
            if "plan" not in f:
                return UNAVAILABLE, ""
            return PLANS[f["plan"]], ("Decided from the stopped scan, then checked by measuring the chosen side directly. "
                                      "The shorter side cannot be told from the stop position; a tie goes right.")
        if name == "bypass_reason":
            reason = f.get("reason", 0)
            if not reason:
                return "—", "No stop or decision event reported."
            prefix = "STOPPED · " if reason in STOP_REASONS else ""
            early = " · a line was crossed before the expected point and ignored" if f.get("line_early") else ""
            return prefix + REASONS[reason] + early, f"Event {f.get('event_seq', 0)}."
        if name == "bypass_confidence":
            return (CONFIDENCE[f["confidence"]] if "confidence" in f and f.get("closest_cm") else UNAVAILABLE,
                    "Agreement of the settled echo batches in the stopped scan; not a claim about object size.")
        if name == "bypass_closest":
            if not f.get("closest_cm"):
                return UNAVAILABLE, "No obstacle return in the stopped scan."
            return (f"{f['closest_cm']} cm · measured (head commanded {f.get('closest_deg', 90)}°)",
                    "Nearest confident return. The commanded head angle is not the direction of the reflecting point.")
        if name == "bypass_width":
            if f.get("width_state") == 1 and f.get("width_max_cm"):
                return (f"≤ {f['width_max_cm']} cm · estimate (upper bound)",
                        "Flat face square to the car, both drop-outs outside the calibrated beam. Not a measured width.")
            return ("unresolved · not measurable from a stopped scan",
                    "A flat face returns its mirror echo across the whole beam, so the drop-out angle shows the beam, not the edge.")
        if name == "bypass_sides":
            if "left" not in f:
                return UNAVAILABLE, ""
            return (f"L: {SIDE_EVIDENCE[f['left']]} · R: {SIDE_EVIDENCE[f['right']]}",
                    "Evidence only. An unobserved side is never assumed clear; the chosen side is measured facing it.")
        if name == "bypass_edge":
            lo, hi = f.get("edge_lo_cm"), f.get("edge_hi_cm")
            if lo is None or (not lo and not hi and not f.get("side")):
                return UNAVAILABLE, ""
            if not hi:
                return f"> {lo} cm from the line · still looking", "Last sideways offset at which the lane ahead was blocked."
            return (f"{lo}–{hi} cm from the line · measured bracket",
                    "Between the last blocked and the first clear look ahead (wheel odometry). One edge only: not a width.")
        if name == "bypass_length":
            lo, hi = f.get("end_lo_cm"), f.get("end_hi_cm")
            if lo is None or (not lo and not hi):
                return UNAVAILABLE, ""
            if not hi:
                return f"> {lo} cm · still alongside", "Last position at which the way back to the line was blocked."
            return (f"{lo}–{hi} cm · measured bracket",
                    "Obstacle length along the path, between the last blocked and first clear look across (wheel odometry).")
        if name == "bypass_position":
            if "lateral_mm" not in f:
                return UNAVAILABLE, ""
            return (f"{f['lateral_mm']} mm from the line · {f.get('along_mm', 0)} mm past the stop · estimate",
                    "Dead reckoning from the encoders with turns assumed exact; an estimate, not a position measurement.")
        if name == "bypass_look":
            if not f.get("peek_kind"):
                return "—", "No look taken yet."
            echo = f"nearest echo {f['peek_cm']} cm" if f.get("peek_cm") else "no echo"
            return (f"{PEEK_KIND[f['peek_kind']]}: {PEEK_CLASS[f.get('peek_class', 0)]} ({echo})",
                    "Clear needs two full batches with no echo inside the lane; one missing echo never counts as clear.")
        return UNAVAILABLE, ""


CARD_FIELDS = (
    ("bypass_state", "Bypass / recovery state"), ("bypass_decision", "Decision · side"),
    ("bypass_reason", "Stop reason / last event"), ("bypass_confidence", "Profile confidence"),
    ("bypass_closest", "Nearest surface"), ("bypass_width", "Width"),
    ("bypass_sides", "Side evidence (stopped scan)"), ("bypass_edge", "Near edge"),
    ("bypass_length", "Obstacle length"), ("bypass_position", "Car position"),
    ("bypass_look", "Last look"))
