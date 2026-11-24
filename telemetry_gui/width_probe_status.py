"""Width probe log for the dashboard (firmware app_program/width_probe.c).

The mission firmware sends one record per probe step as five
``command_outcome`` diagnostics (opcode 3, outcome 3). Operations base+1..base+4
carry the values (+20000), operation base comes last and completes the record:
kind 3 | side 1 | off-face 1 | moves 6 | record sequence 5. base is 40 for
even records and 45 for odd ones, so items from two records never mix.
Display only.
"""

OPERATIONS = tuple(range(40, 50))
REASONS = {
    0: "", 1: "done",
    2: "nothing within 80 cm straight ahead",
    3: "too close to turn safely (< 11 cm)",
    4: "something beside the car where it would step",
    5: "no edge found within 30 cm of the start",
    6: "motion fault (wheel stalled, blocked or too slow)",
    7: "lost the box on the first side-step (car not facing it after turning back, or box under ~6 cm)",
    8: "sonar stopped giving readings",
    9: "took longer than 6 minutes",
    10: "too many side-steps",
    11: "mission stopped (GP21, safety stop or motion fault)",
    12: "something much nearer than the box face in front of the car (another object, or the car turned toward the box)",
}
MOTIONS = ("turn out", "drive", "turn back", "line-check wiggle")
SENSORS = ("left IR", "right IR", "both IR")
STATES = ("idle", "first reading", "approaching", "turning", "checking room beside", "side-stepping",
          "measuring", "done", "failed", "restoring the distance to the box", "checking the line (wiggle)",
          "turning on the spot to find the face again", "finding the tape (sideways sweep)")


def is_item(diagnostic):
    fields = diagnostic.get("fields", {})
    return (diagnostic.get("event") == "command_outcome" and fields.get("opcode") == 3 and
            fields.get("outcome") == 3 and fields.get("operation") in OPERATIONS)


def describe(record):
    """One readable line for a completed record."""
    kind, side = record["kind"], record["side"] + 1
    a, b, c, d = record["a"], record["b"], record["c"], record["d"]
    if kind == 0:
        # Re-find the face (20 Nov): small turns on the spot after a turn back heard no echo.
        if d == 0:
            heard = "FACE" if not record["off_face"] else ("no echo" if b >= 4000 else "not the face")
            return f"re-find · turned {a / 10:+.1f}° · reads {b / 10:.1f} cm (face {c / 10:.1f} cm) · {heard}"
        if d == 1:
            return (f"re-find · FACE FOUND AGAIN · car squared up {a / 10:+.1f}° from where it was "
                    f"(it read {b / 10:.1f} cm there) · compass no longer used")
        if d == 2:
            return (f"re-find · the face did not echo over a full arc at any angle · back to the heading it had "
                    f"· this spot is past the edge (read {b / 10:.1f} cm)")
        if d == 3:
            if b == 0:
                return (f"start · face echoes beyond the ±search (from {a / 10:+.1f}° to {c / 10:+.1f}°) · "
                        f"re-find only at the turn check")
            return (f"start · face echoes from {a / 10:+.1f}° to {c / 10:+.1f}° · a re-find needs a "
                    f"{b / 10:.0f}° arc")
        if d == 4:
            return "compass dropped after it had steered the car crooked · searching both edges again"
        if d == 5:
            # Re-anchor (20 Nov): back on the start spot before side 2, square up on the echo arc.
            if record["off_face"]:
                return (f"re-anchor · face echo arc not closed here (middle {b / 10:+.1f}°, start {c / 10:+.1f}°) "
                        f"· no squaring turn · tape wiggle next")
            return (f"re-anchor · squared up {a / 10:+.1f}° (arc middle here {b / 10:+.1f}°, at the start "
                    f"{c / 10:+.1f}°) · tape wiggle next")
        return f"re-find record {d}"
    if kind == 1:
        if record["moves"] == 0:
            return f"face {b / 10:.1f} cm straight ahead · start · 90° turn = {d / 10:.1f}° command"
        where = "PAST THE EDGE" if record["off_face"] else "on the face"
        # -32000 = no compass; the link can deliver it wrapped to 16 bits (33536).
        heading = "compass —" if d in (-32000, 33536) else f"heading {d / 10:+.1f}° vs start"
        return (f"side {side} · sonar {a / 10:+.1f} cm sideways · reads {b / 10:.1f} cm "
                f"(expected {c / 10:.1f} cm) · {where} · {heading}")
    if kind == 2:
        return (f"DONE · width {b / 10:.1f} cm · raw span {a / 10:.1f} cm · "
                f"edges {c / 10:.1f} / {d / 10:.1f} cm from the start (spill removed)")
    if kind == 6:
        return (f"edge side {side} · sonar lost the face {a / 10:.1f} cm out · face {b / 10:.1f} cm away "
                f"→ beam spill {c / 10:.1f} cm · edge at {d / 10:.1f} cm")
    if kind == 3:
        state = STATES[b] if 0 <= b < len(STATES) else str(b)
        return (f"STOPPED · {REASONS.get(a, f'reason {a}')} · while {state} · "
                f"after {c} side-steps · sonar {d / 10:+.1f} cm sideways")
    if kind == 4:
        used = "used" if d else "rejected (out of range), using the default"
        return (f"odometry from the approach · {a}/1000 true per encoder mm · sonar travel "
                f"{b / 10:.1f} cm / encoder {c / 10:.1f} cm · {used}")
    if kind == 7 and d & 256:
        # Tape home (24 Nov): sideways sweep of the IR across the tape before each side and at the end.
        where = {1: "before side 1", 2: "before side 2", 3: "at the end"}.get(c // 10, f"home {c // 10}")
        sensor = SENSORS[c % 10] if 0 <= c % 10 < len(SENSORS) else f"sensor {c % 10}"
        if record["off_face"]:
            if a == 1:
                seen = " and ".join(n for i, n in enumerate(("left IR", "right IR")) if b & (1 << i))
                why = (f"no full tape crossing ({seen} read dark only partly)" if b else
                       "neither IR read dark at all: no tape here, homing off for this run")
            elif a == 2:
                why = f"the two IR saw the tape {b / 10:.1f} cm apart"
            elif a == 3:
                why = f"dark at {b / 10:+.1f} cm is too far from where the line should be"
            else:
                why = f"reason {a}"
            return f"tape home {where} · tape NOT found · {why} · carrying on from the encoders"
        return (f"TAPE HOME {where} · {sensor} · position was {a / 10:+.1f} cm off · re-zeroed on the tape "
                f"(dark {b / 10:.1f} cm) · driving onto the line")
    if kind == 7 and record["off_face"]:
        motion = MOTIONS[d // 10] if 0 <= d // 10 < len(MOTIONS) else f"motion {d // 10}"
        sensor = SENSORS[d % 10] if 0 <= d % 10 < len(SENSORS) else f"sensor {d % 10}"
        if a == 1:
            why = f"dark {c / 10:.1f} cm long around {b / 10:+.1f} cm (tape must read 1.2-3.0 cm)"
        elif a == 2:
            why = (f"dark began in the {MOTIONS[c] if 0 <= c < len(MOTIONS) else c} and ended in the turn back "
                   f"at {b / 10:+.1f} cm (graze)")
        elif a == 3:
            why = f"only this sensor crossed this move, at {b / 10:+.1f} cm"
        elif a == 4:
            why = f"correction {b / 10:+.1f} cm is over the {c / 10:.1f} cm limit"
        elif a == 5:
            why = f"already dark when the motion started (at {b / 10:+.1f} cm), start unknown"
        elif a == 7:
            why = (f"the wiggle on the line did not see the tape with both sensors: left IR crossed {b % 10}, "
                   f"read dark in {b // 10}/3 sweeps; right IR crossed {c % 10}, read dark in {c // 10}/3 sweeps"
                   + (" · NO dark at all: tape not under the IR here, returning to the line is off for this run"
                      if b < 10 and c < 10 else ""))
        elif a == 6:
            why = f"estimate went {b / 10:+.1f} → {c / 10:+.1f} cm across the line but the IR never went dark"
        else:
            why = f"reason {a}"
        return f"tape NOT used · {motion} · {sensor} · {why}"
    if kind == 7 and d & 8:
        # Relative tape fix (20 Nov): the first straight-drive crossing is the reference;
        # a later one elsewhere is drift since then.
        if d & 16:
            return f"tape reference · straight drive saw the line at {b / 10:+.1f} cm (later crossings are compared to this)"
        if d & 128:
            return (f"tape crossing ignored · left IR {b / 10:+.1f} cm and right IR {c / 10:+.1f} cm disagree "
                    f"by {a / 10:.1f} cm")
        if d & 32:
            return (f"tape crossing ignored · line at {b / 10:+.1f} cm vs reference {c / 10:+.1f} cm: "
                    f"{a / 10:+.1f} cm is too big to be drift")
        if d & 64:
            return (f"tape check · line at {b / 10:+.1f} cm vs reference {c / 10:+.1f} cm · drift "
                    f"{a / 10:+.1f} cm, too small to correct")
        sides = " and ".join(f"side {i + 1}" for i in range(2) if d & (1 << i)) or "no edges"
        return (f"TAPE DRIFT FIX · line at {b / 10:+.1f} cm vs reference {c / 10:+.1f} cm · car had drifted "
                f"{a / 10:+.1f} cm · corrected {sides}")
    if kind == 7 and d & 4:
        return (f"re-anchor · tape wiggle on the line · car really {b / 10:+.1f} cm sideways "
                f"(estimate was {a / 10:+.1f} cm off) · side 1 kept as measured · tape {c / 10:.1f} cm wide")
    if kind == 7:
        sides = " and ".join(f"side {i + 1}" for i in range(2) if d & (1 << i)) or "no edges yet"
        return (f"tape fix · IR crossed the line · car really {b / 10:+.1f} cm sideways "
                f"(estimate was {a / 10:+.1f} cm off) · corrected {sides} · tape {c / 10:.1f} cm wide")
    if kind == 5:
        return f"approach {d} · face {b / 10:.1f} cm · driving {a / 10:.1f} cm toward {c / 10:.0f} cm"
    return f"record kind {kind}"


class WidthProbeStatus:
    """Assembles records from the item stream of one robot session."""

    def __init__(self):
        self.session = None
        self.values = {}
        self.last = None  # last completed record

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
        base = 40 if operation < 45 else 45
        if operation != base:
            self.values[operation] = value - 20000
            return None
        ops = [base + i for i in range(1, 5)]
        complete = all(op in self.values for op in ops) and ((value >> 11) & 1) == (base == 45)
        values, self.values = self.values, {}
        if not complete:
            return None
        record = dict(kind=value & 7, side=(value >> 3) & 1, off_face=(value >> 4) & 1,
                      moves=(value >> 5) & 63, seq=(value >> 11) & 31,
                      a=values[ops[0]], b=values[ops[1]], c=values[ops[2]], d=values[ops[3]])
        self.values = {}
        record["text"] = describe(record)
        self.last = record
        return record
