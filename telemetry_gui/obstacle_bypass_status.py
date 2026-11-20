"""Obstacle bypass log for the dashboard (firmware app_program/obstacle_bypass.c).

Same five-item layout as the width probe's records (width_probe_status.py):
head, a, b, c, d. The operation field is 6 bits (0..63), so even records use
operations 50..54 and odd ones 55, 56, 60, 61, 62 (head first in each list).
The a..d items carry their value +20000; the head comes last and completes the
record: kind 3 | side 1 | flag 1 | turns 6 | record sequence 5.
Display only.
"""

OPS = ((50, 51, 52, 53, 54), (55, 56, 60, 61, 62))  # per record parity: head, a, b, c, d
OPERATIONS = OPS[0] + OPS[1]
_WHERE = {op: (parity, index) for parity, ops in enumerate(OPS) for index, op in enumerate(ops)}
REASONS = {
    0: "", 1: "back on the line",
    2: "nothing ahead any more: line following resumed",
    3: "no room to side-step on either side",
    4: "something ahead in the lane (or on the way back to the line)",
    5: "box side still there after 1 m / 6 looks",
    6: "the tape was not found on the way back",
    7: "sonar stopped giving readings",
    8: "took longer than 2.5 minutes",
    9: "mission stopped (GP21, safety stop or motion fault)",
    10: "crossed the tape but it was not under the IR after turning onto it",
}
STATES = ("idle", "first look at the box", "turning out", "side-stepping", "turning ahead", "driving past",
          "turning to look at the box side", "turning back", "stepping further", "turning onto the diagonal",
          "driving back to the line", "creeping onto the tape", "turning onto the line", "searching for the tape",
          "done", "failed", "backing away from the box side (lane restore)",
          "squaring up on the box side (first look was clear)")


def side_name(side):
    # Side 0 is the probe's side 0: the car's right (WP_SIDE0_IS_RIGHT 1).
    return "right" if side == 0 else "left"


def is_item(diagnostic):
    fields = diagnostic.get("fields", {})
    return (diagnostic.get("event") == "command_outcome" and fields.get("opcode") == 3 and
            fields.get("outcome") == 3 and fields.get("operation") in OPERATIONS)


def describe(record):
    """One readable line for a completed record."""
    kind, side = record["kind"], side_name(record["side"])
    a, b, c, d = record["a"], record["b"], record["c"], record["d"]
    if kind == 0:
        if d == 0:
            return (f"bypass setup · 90° turn command {a / 10:.1f}° · odometry {b} ‰ · "
                    f"start offset {c / 10:+.1f} cm")
        reading = "no echo" if b >= 4000 else f"{b / 10:.1f} cm"
        if d == 9:
            return (f"SQUARE-UP · keeping heading {a / 10:+.1f}° as square "
                    f"(shortest echo {reading}): the car was that far off")
        echo = "box side heard" if record["flag"] else "nothing"
        return f"square-up try {d} · turned {a / 10:+.1f}° · {reading} · {echo}"
    if kind == 1:
        edges = "probe edges" if record["flag"] else "no probe: assumed edges"
        return (f"bypass START · going round on the {side} · box {b / 10:.1f} cm ahead · near edge "
                f"{d / 10:.1f} cm ({edges}) · side-step {a / 10:.1f} cm · first look {c / 10:.1f} cm past the start")
    if kind == 2:
        reading = "no echo" if b >= 4000 else f"{b / 10:.1f} cm"
        state = STATES[c] if 0 <= c < len(STATES) else str(c)
        then = " · trying the other side" if record["flag"] else ""
        return f"NO ROOM after {state} · needs {a / 10:.1f} cm, reads {reading}{then}"
    if kind == 3:
        reading = "no echo" if b >= 4000 else f"{b / 10:.1f} cm"
        look = d % 100
        if record["flag"]:
            return (f"look {look} · {a / 10:.1f} cm past the start · box side still there ({reading}, "
                    f"≤ {c / 10:.1f} cm) · going further")
        if d >= 100:
            return (f"look {look} · {a / 10:.1f} cm past the start · clear again ({reading}) · "
                    f"whole car past the box: straight in to the line")
        return (f"look {look} · {a / 10:.1f} cm past the start · clear ({reading}) · "
                f"one more step so the car's side clears the box corner")
    if kind == 4:
        if c == 0 and d == 0:
            angle = "only one IR crossed: square assumed"
        elif c == 0:
            angle = f"IR crossings {d:+d} mm apart: angle out of range, square assumed"
        else:
            angle = f"crossing angle {c / 10:.1f}° (90 = square; IR crossings {d:+d} mm apart)"
        early = " · dark readings before the window ignored" if record["flag"] else ""
        return f"TAPE reached after {a / 10:.1f} cm straight in (expected {b / 10:.1f} cm) · {angle}{early}"
    if kind == 5:
        how = REASONS.get(a, f"reason {a}")
        search = " · needed the small search turns" if record["flag"] else ""
        return (f"bypass DONE · {how} · {b} s · {record['turns']} turns · lane {c / 10:.1f} cm out · "
                f"{d / 10:.1f} cm past the start{search}")
    if kind == 7:
        return (f"way in without the tape · drove {d / 10:.1f} cm · {a} IR readings · Left IR dark {b} · "
                f"Right IR (middle) dark {c}")
    if kind == 6:
        state = STATES[b] if 0 <= b < len(STATES) else str(b)
        if b == 10:  # driving in to the line: c = first dark reading, d = expected travel
            early = " · that dark was before the window and ignored" if record["flag"] else ""
            dark = ("the IR never read dark" if c < 0 else f"first dark reading after {c / 10:.1f} cm{early}")
            return (f"bypass STOPPED · {REASONS.get(a, f'reason {a}')} · driving in, tape expected after "
                    f"{d / 10:.1f} cm · {dark}")
        return (f"bypass STOPPED · {REASONS.get(a, f'reason {a}')} · while {state} · "
                f"{c / 10:.1f} cm past the start, {d / 10:.1f} cm out")
    return f"bypass record kind {kind}"


class ObstacleBypassStatus:
    """Assembles records from the item stream of one robot session."""

    def __init__(self):
        self.session = None
        self.values = {}
        self.last = None

    def ingest(self, diagnostic):
        """Returns a completed record dict, or None."""
        if not is_item(diagnostic):
            return None
        if diagnostic.get("session_id") != self.session:
            self.session, self.values, self.last = diagnostic.get("session_id"), {}, None
        fields = diagnostic["fields"]
        operation, value = fields["operation"], fields.get("command_sequence")
        if type(value) is not int or not 0 <= value <= 0xffff:
            return None
        parity, index = _WHERE[operation]
        if index:
            self.values[operation] = value - 20000
            return None
        ops = OPS[parity][1:]
        complete = all(op in self.values for op in ops) and ((value >> 11) & 1) == parity
        values, self.values = self.values, {}
        if not complete:
            return None
        record = dict(kind=value & 7, side=(value >> 3) & 1, flag=(value >> 4) & 1,
                      turns=(value >> 5) & 63, seq=(value >> 11) & 31,
                      a=values[ops[0]], b=values[ops[1]], c=values[ops[2]], d=values[ops[3]])
        record["text"] = describe(record)
        self.last = record
        return record
