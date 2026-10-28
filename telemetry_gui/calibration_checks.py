"""Passive calibration evidence from fresh snapshots. Never changes firmware."""
from statistics import median


class RangeTrial:
    count = 10

    def __init__(self):
        self.active = False
        self.samples = []
        self.previous_result = None
        self.message = "Place a flat target at the reference distance; collect 10 readings."
        self.key = None

    def start(self, reference, session, baseline, now):
        if not 2 <= reference <= 400:
            raise ValueError("Reference must be 2–400 cm")
        self.reference = float(reference)
        self.session = session
        self.key = baseline
        self.started = now
        self.samples = []
        self.active = True
        self.last_acquisition = None
        self.message = "Collecting distinct fresh forward samples; keep the target still."

    def cancel(self, reason="Trial canceled; previous completed result retained."):
        self.active = False
        self.message = reason

    def update(self, data, received_at, now, permitted):
        if not self.active:
            return
        if data.get("session_id") != self.session:
            self.cancel("Robot restarted; trial canceled. Previous completed result retained.")
            return
        if not permitted:
            self.cancel("Fresh stopped forward sensing was lost; trial canceled. Previous result retained.")
            return
        if now - self.started > 8:
            self.cancel("Trial timed out before 10 valid readings. Check echoes/telemetry. Previous result retained.")
            return
        key = (data.get("sequence"), received_at)
        if key == self.key:
            return
        self.key = key
        age = data.get("range_age_ms", 65535)
        value = data.get("distance")
        if (not data.get("range_valid") or age > 300 or type(value) not in (int, float) or not 1 <= value <= 400):
            self.message = f"{len(self.samples)}/10 readings; invalid/stale echo skipped."
            return
        acquisition = ((data.get("uptime_ms", 0) + data.get("_packet_elapsed_ms", 0) - age) & 0xffffffff)
        if acquisition == self.last_acquisition:
            return  # A status request can republish the same physical sample.
        self.last_acquisition = acquisition
        self.samples.append(float(value))
        self.message = f"{len(self.samples)}/10 distinct valid readings. Keep the target still."
        if len(self.samples) < self.count:
            return
        value = median(self.samples)
        spread = max(self.samples)-min(self.samples)
        if spread > max(3, self.reference*.05):
            self.cancel(f"Trial rejected: spread {spread:.1f} cm is too large. Keep target still; previous completed result retained.")
            return
        self.previous_result = dict(reference_cm=self.reference, median_cm=value,
            min_cm=min(self.samples), max_cm=max(self.samples), error_cm=value-self.reference,
            samples=len(self.samples), session_id=self.session, applied=False)
        self.active = False
        self.message = (f"Reference {self.reference:.1f} cm · median {value:.1f} cm · error {value-self.reference:+.1f} cm · "
                        f"spread {spread:.1f} cm over 10 readings. Diagnostic comparison only; no correction applied or saved.")


class IrSurfaceTrial:
    def __init__(self):
        self.session = None
        self.surfaces = {}

    def capture(self, surface, data):
        if data.get("session_id") != self.session:
            self.session = data.get("session_id")
            self.surfaces = {}
        if surface not in ("WHITE", "BLACK") or data.get("line_age_ms",65535) > 100:
            return "Capture rejected: wait for a fresh IR sample."
        levels = (data.get("l"), data.get("r"))
        if any(type(value) not in (bool, int) or value not in (0, 1) for value in levels):
            return "Capture rejected: IR readings are invalid."
        self.surfaces[surface] = levels
        if len(self.surfaces) < 2:
            return f"{surface} levels captured: left {levels[0]}, right {levels[1]}. Now capture the other surface."
        white, black = self.surfaces["WHITE"], self.surfaces["BLACK"]
        results = [f"{name}: " + ("PASS (white=0, black=1)" if (w,b) == (0,1) else
                   "REVERSED polarity; check wiring/configuration" if (w,b) == (1,0) else
                   "NO CONTRAST; adjust height/trimmer and repeat")
                   for name,w,b in zip(("Left", "Right"),white,black)]
        return "; ".join(results) + ". Guided digital check only; hardware thresholds are not changed."
