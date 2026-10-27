"""Advisory geometry for the desktop sonar view, never a navigation decision.

The sensor reports slant range, not a Cartesian obstacle boundary. This module
groups adjacent returns by forward-depth continuity so a flat face is not split
merely because its edge rays travel farther. An acoustic span is shown only
when both sides of that group have valid, farther neighbouring returns.
Ultrasonic beam spread and 10-degree sampling still prevent a physical-width
accuracy claim. All floating-point arithmetic here runs on the PC only.
"""
from dataclasses import dataclass
import math
from statistics import median

ANGLES = tuple(range(30, 151, 10))
MAX_RANGE_CM = 400
MAX_PROFILE_AGE_MS = 15000


@dataclass(frozen=True)
class ReturnPoint:
    index: int
    angle_deg: int
    range_cm: float
    right_cm: float
    forward_cm: float


@dataclass(frozen=True)
class ReturnGroup:
    points: tuple
    depth_cm: float
    nearest_cm: float

    @property
    def first(self):
        return self.points[0]

    @property
    def last(self):
        return self.points[-1]


@dataclass(frozen=True)
class ProfileAnalysis:
    points: tuple
    groups: tuple
    foreground_index: int | None
    invalid_indices: tuple
    current: bool
    width_available: bool
    acoustic_span_cm: float | None
    edge_angle_intervals: tuple
    sampling_span_interval_cm: tuple | None
    reason_codes: tuple
    reason: str
    suggestion: str
    confidence: str
    nearly_equal_ranges: bool

    @property
    def foreground(self):
        return self.groups[self.foreground_index] if self.foreground_index is not None else None


def depth_tolerance(depth_cm):
    """A display grouping heuristic, not an accuracy/clearance tolerance."""
    return max(6.0, .15 * depth_cm)


def _point(index, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if not math.isfinite(value) or not 1 <= value <= MAX_RANGE_CM:
        return None
    angle = ANGLES[index]
    radians = math.radians(angle)
    return ReturnPoint(index, angle, value, value * math.cos(radians), value * math.sin(radians))


def analyze_profile(distances, *, current=True, age_ms=0, ready=True, scanning=False,
                    hardware_enabled=True):
    """Return a bounded interpretation of exactly thirteen filtered ranges.

    Missing/invalid rays split groups and never count as observed free space.
    The optional sampling interval brackets the apparent face at adjacent ray
    angles under a locally constant-depth assumption; it is not a confidence
    interval and excludes the sensor's unknown acoustic beam error.
    """
    values = list(distances or [])
    shape_ok = len(values) == len(ANGLES)
    values = (values + [0] * len(ANGLES))[:len(ANGLES)]
    indexed = tuple(_point(i, value) for i, value in enumerate(values))
    points = tuple(point for point in indexed if point is not None)
    invalid = tuple(i for i, point in enumerate(indexed) if point is None)
    group_points = []
    for point in points:
        previous = group_points[-1][-1] if group_points else None
        continuous = (previous is not None and point.index == previous.index + 1 and
                      abs(point.forward_cm - previous.forward_cm) <=
                      depth_tolerance(min(point.forward_cm, previous.forward_cm)))
        if continuous:
            group_points[-1].append(point)
        else:
            group_points.append([point])
    groups = tuple(ReturnGroup(tuple(group), median(p.forward_cm for p in group),
                               min(p.range_cm for p in group)) for group in group_points)
    foreground_index = min(range(len(groups)), key=lambda i: (groups[i].nearest_cm,
                           -len(groups[i].points))) if groups else None
    foreground = groups[foreground_index] if foreground_index is not None else None
    equal_ranges = (len(points) >= 5 and max(p.range_cm for p in points) -
                    min(p.range_cm for p in points) <= max(2, .04 * median(p.range_cm for p in points)))
    codes = []
    if not shape_ok:
        codes.append("invalid_profile_length")
    if not hardware_enabled:
        codes.append("hardware_disabled")
    if scanning:
        codes.append("scan_in_progress")
    elif not ready:
        codes.append("scan_required")
    if not current or age_ms > MAX_PROFILE_AGE_MS:
        codes.append("stale_profile")
    usable = not codes
    span = interval = None
    edges = []
    if not points:
        codes.append("no_valid_returns")
    elif foreground:
        if len(foreground.points) < 2:
            codes.append("single_ray")
        for side, endpoint, neighbour_index in (
                ("right", foreground.first, foreground.first.index - 1),
                ("left", foreground.last, foreground.last.index + 1)):
            if not 0 <= neighbour_index < len(indexed):
                codes.append("scan_limit_" + side)
                continue
            neighbour = indexed[neighbour_index]
            if neighbour is None:
                codes.append("missing_neighbour_" + side)
                continue
            if neighbour.forward_cm <= endpoint.forward_cm + depth_tolerance(endpoint.forward_cm):
                codes.append("no_background_" + side)
                continue
            edges.append(tuple(sorted((endpoint.angle_deg, neighbour.angle_deg))))
        bounded = len(edges) == 2 and len(foreground.points) >= 2
        if usable and bounded:
            span = max(p.right_cm for p in foreground.points) - min(p.right_cm for p in foreground.points)
            outer_right = foreground.first.angle_deg - 10
            outer_left = foreground.last.angle_deg + 10
            outer_span = (foreground.depth_cm / math.tan(math.radians(outer_right)) -
                          foreground.depth_cm / math.tan(math.radians(outer_left)))
            interval = (span, max(span, outer_span))
    if equal_ranges:
        codes.append("nearly_equal_slant_ranges")
    width_available = span is not None
    if "hardware_disabled" in codes:
        reason = "Ultrasonic hardware is disabled."
        suggestion = "Verify 3.3 V-safe ECHO wiring before confirming the hardware gate."
    elif "scan_in_progress" in codes:
        reason = "Scan is in progress; no completed current width is available."
        suggestion = "Keep the robot still and wait for the scan to finish."
    elif "stale_profile" in codes:
        reason = "These returns are expired or communication is stale."
        suggestion = "Restore live telemetry and run Scan while stopped again."
    elif "scan_required" in codes:
        reason = "A completed scan is required to estimate an acoustic span."
        suggestion = "Disarm, keep the robot still and click Scan while stopped."
    elif "invalid_profile_length" in codes:
        reason = "The profile does not contain all thirteen angle slots."
        suggestion = "Check the binary protocol/schema and rerun a stopped scan."
    elif "no_valid_returns" in codes:
        reason = "No usable echo returns were received."
        suggestion = "Check sensor wiring, power, the ECHO gate, target distance and target material."
    elif width_available:
        reason = "Both foreground/background transitions were observed."
        suggestion = "Repeat at another position and compare with a ruler; beam spread remains uncalibrated."
    elif "single_ray" in codes:
        reason = "The nearest return occupies only one angle; its span is unresolved."
        suggestion = "Use a larger target or move closer, then repeat the scan with background visible on both sides."
    elif any(code.startswith("missing_neighbour") for code in codes):
        reason = "A missing echo beside the nearest group cannot establish an object edge."
        suggestion = "Expose a reflecting background beyond both box edges and repeat the scan."
    elif any(code.startswith("scan_limit") for code in codes):
        reason = "The nearest group reaches a scan limit; both object edges are not bracketed."
        suggestion = "Move the box farther away or centre it so background is visible on both sides."
    else:
        reason = "The adjacent returns do not establish farther background on both sides."
        suggestion = "Separate the box from background clutter and repeat the stopped scan."
    if equal_ranges:
        suggestion += " Nearly equal slant ranges: watch the sensor itself rotate; a fixed sensor or curved/wide reflector can produce this pattern."
    confidence = "Limited: 10-degree samples; acoustic beam error uncalibrated" if width_available else "Unresolved"
    return ProfileAnalysis(points, groups, foreground_index, invalid, usable, width_available,
                           span, tuple(edges), interval, tuple(codes), reason, suggestion,
                           confidence, equal_ranges)
