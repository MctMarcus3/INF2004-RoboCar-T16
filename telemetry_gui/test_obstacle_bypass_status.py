"""Obstacle bypass record decoder (obstacle_bypass_status.py) against the
firmware's item layout (robot_navigation.c, operations 60..69)."""
from obstacle_bypass_status import ObstacleBypassStatus, OPS, OPERATIONS
import width_probe_status


def items(seq, kind, side, flag, turns, a, b, c, d, session="s1"):
    """The five command_outcome items the firmware sends for one record."""
    ops = OPS[seq & 1]
    head = (kind & 7) | ((side & 1) << 3) | ((flag & 1) << 4) | ((turns & 63) << 5) | ((seq & 31) << 11)
    words = [head, a + 20000, b + 20000, c + 20000, d + 20000]
    for i in range(1, 6):
        yield {"event": "command_outcome", "session_id": session,
               "fields": {"opcode": 3, "outcome": 3, "operation": ops[i % 5], "command_sequence": words[i % 5]}}


def feed(status, seq, *record):
    out = None
    for item in items(seq, *record):
        result = status.ingest(item)
        out = result or out
    return out


def test_records():
    status = ObstacleBypassStatus()
    start = feed(status, 1, 1, 0, 1, 0, 311, 200, 548, 81, )
    assert start["kind"] == 1 and "right" in start["text"] and "31.1 cm" in start["text"]
    peek = feed(status, 2, 3, 0, 0, 3, 548, 4000, 302, 1)
    assert "clear (no echo)" in peek["text"]
    tape = feed(status, 3, 4, 0, 0, 4, 187, 190, 873, -2)
    assert "87.3°" in tape["text"] and "-2 mm" in tape["text"]
    again = feed(status, 7, 3, 0, 0, 9, 620, 4000, 302, 104)
    assert "straight in" in again["text"] and again["text"].startswith("look 4")
    one = feed(status, 4, 4, 0, 0, 4, 287, 297, 0, 0)
    assert "only one IR" in one["text"]
    done = feed(status, 5, 5, 1, 1, 6, 1, 27, 36, 900)
    assert "DONE" in done["text"] and "search" in done["text"] and done["side"] == 1
    failed = feed(status, 6, 6, 0, 0, 5, 6, 10, 640, 50)
    assert "STOPPED" in failed["text"] and "tape was not found" in failed["text"]
    setup = feed(status, 8, 0, 0, 0, 0, 830, 860, -12, 0)
    assert "90° turn command 83.0°" in setup["text"] and "-1.2 cm" in setup["text"]
    tried = feed(status, 9, 0, 0, 1, 4, 100, 70, 302, 1)
    assert "try 1" in tried["text"] and "+10.0°" in tried["text"] and "heard" in tried["text"]
    kept = feed(status, 10, 0, 0, 1, 7, -200, 90, 302, 9)
    assert "SQUARE-UP" in kept["text"] and "-20.0°" in kept["text"]


def test_lost_item_drops_record():
    status = ObstacleBypassStatus()
    lost = list(items(1, 3, 0, 1, 3, 400, 140, 302, 1))
    del lost[1]
    assert all(status.ingest(item) is None for item in lost)
    assert feed(status, 2, 3, 0, 1, 3, 500, 140, 302, 2)["flag"] == 1


def test_other_items_ignored():
    status = ObstacleBypassStatus()
    probe = {"event": "command_outcome", "fields": {"opcode": 3, "outcome": 3, "operation": 40, "command_sequence": 1}}
    assert status.ingest(probe) is None


def test_operations_fit_and_do_not_clash():
    # The firmware's operation field is 6 bits.
    assert all(0 <= op <= 63 for op in OPERATIONS) and len(set(OPERATIONS)) == 10
    assert not set(OPERATIONS) & set(width_probe_status.OPERATIONS)
    assert not set(OPERATIONS) & (set(range(8, 40)) | {57, 58, 59})


if __name__ == "__main__":
    test_records()
    test_lost_item_drops_record()
    test_other_items_ignored()
    test_operations_fit_and_do_not_clash()
    print("obstacle bypass status: all passed")
