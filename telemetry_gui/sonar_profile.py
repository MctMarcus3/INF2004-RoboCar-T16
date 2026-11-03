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
class BoundaryEvidence:
    """Observed depth transition, not a measured physical edge.

    Lateral positions project the two bounding angles onto the foreground's
    median depth. They only illustrate the same flat-face model as the width
    estimate; a wide acoustic beam can put the real edge outside this bracket.
    """
    side: str
    inner: ReturnPoint
    outer: ReturnPoint
    depth_cm: float

    @property
    def angle_interval(self):
        return tuple(sorted((self.inner.angle_deg, self.outer.angle_deg)))

    @property
    def lateral_interval_cm(self):
        return tuple(sorted(self.depth_cm / math.tan(math.radians(angle))
                            for angle in self.angle_interval))

    @property
    def midpoint_right_cm(self):
        return self.depth_cm / math.tan(math.radians(sum(self.angle_interval) / 2))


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
    estimated_width_cm: float | None = None
    observed_span_cm: float | None = None
    boundaries: tuple = ()

    @property
    def adjacent_segments(self):
        """Only observed, consecutive slots in a single depth-continuous group."""
        return tuple((first, second) for group in self.groups
                     for first, second in zip(group.points, group.points[1:])
                     if second.index == first.index + 1)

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


def coarse_scan(data):
    """Mission SCAN is state 5; only mission acquisition ends at progress 5.

    Stopped detailed diagnostics always finish at 18 and clear ready on start.
    These existing fields identify the sparse result without extra wire bits.
    """
    if data.get("feature_revision", 0) < 1:
        return False
    if data.get("scan_targeted"):
        return True  # Coarse array remains sparse when the separate fine window exists.
    return bool((data.get("profile_ready") and data.get("scan_progress") == 5) or
                (data.get("running") and data.get("nav_state") == 5 and not data.get("diagnostic_scan")
                 and not data.get("profile_ready") and data.get("scan_progress", 0) <= 5))


def fine_points(data):
    """Separate 5-degree medians; never interpolate unsampled coarse slots."""
    start, values = data.get("fine_start_deg", 0), data.get("fine_distances_cm", ())
    if type(start) is not int or not 30 <= start <= 130 or not isinstance(values,(list,tuple)) or len(values) != 5:
        return ()
    points = []
    for i, cm in enumerate(values):
        if type(cm) is int and 1 <= cm <= MAX_RANGE_CM:
            a = start + i * 5
            radians = math.radians(a)
            points.append(ReturnPoint(13+i, a, cm, cm*math.cos(radians), cm*math.sin(radians)))
    return tuple(points)


def scan_point_label(point, data):
    return (f"F{point.index-12}" if point.index >= 13 else
            f"#{point.index//3+1 if coarse_scan(data) else point.index+1}")


def analyze_profile(distances, *, current=True, age_ms=0, ready=True, scanning=False,
                    hardware_enabled=True, servo_pwm_status=0, scan_pwm_fault=False, coarse=False):
    """Return a bounded interpretation of exactly thirteen filtered ranges.

    Missing/invalid rays split groups and never count as observed free space.
    The optional sampling interval brackets the apparent face at adjacent ray
    angles under a locally constant-depth assumption; it is not a confidence
    interval and excludes the sensor's unknown acoustic beam error.
    """
    values = list(distances or [])
    shape_ok = len(values) == len(ANGLES)
    values = (values + [0] * len(ANGLES))[:len(ANGLES)]
    indexed = tuple(_point(i, value) if not coarse or i % 3 == 0 else None
                    for i, value in enumerate(values))
    points = tuple(point for point in indexed if point is not None)
    invalid = tuple(i for i, point in enumerate(indexed) if point is None and (not coarse or i % 3 == 0))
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
    # Match the firmware's nearest-ray tie break: prefer the return closest to
    # straight ahead. Group size must not make the desktop select another object
    # from the one reported in the firmware's width/closest-return fields.
    foreground_index = min(range(len(groups)), key=lambda i: (groups[i].nearest_cm,
                           min(abs(p.index - 6) for p in groups[i].points
                               if p.range_cm == groups[i].nearest_cm))) if groups else None
    foreground = groups[foreground_index] if foreground_index is not None else None
    equal_ranges = (len(points) >= 5 and max(p.range_cm for p in points) -
                    min(p.range_cm for p in points) <= max(2, .04 * median(p.range_cm for p in points)))
    codes = []
    if servo_pwm_status in (2, 3, 4, 5):
        codes.append("servo_signal_fault")
    if scan_pwm_fault:
        codes.append("scan_pwm_fault")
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
    span = interval = estimated_width = observed_span = None
    edges = []
    boundaries = []
    if not points:
        codes.append("no_valid_returns")
    elif foreground:
        if usable and len(foreground.points) >= 2:
            observed_span = (max(p.right_cm for p in foreground.points) -
                             min(p.right_cm for p in foreground.points))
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
            boundaries.append(BoundaryEvidence(side, endpoint, neighbour, foreground.depth_cm))
        bounded = len(edges) == 2 and len(foreground.points) >= 2
        if usable and bounded and not equal_ranges:
            span = observed_span
            # Each transition lies somewhere between two sampled angles. A
            # midpoint projection gives a useful estimate without pretending we
            # measured an exact edge. Assume a locally flat face at the group's
            # median forward depth; no filled box, material recognition or beam
            # calibration is implied. Suppress an inconsistent model rather than
            # clamping a noisy/angled surface into an invented object width.
            right_angle = math.radians(sum(edges[0]) / 2)
            left_angle = math.radians(sum(edges[1]) / 2)
            candidate = foreground.depth_cm * (1 / math.tan(right_angle) -
                                               1 / math.tan(left_angle))
            outer_right = foreground.first.angle_deg - 10
            outer_left = foreground.last.angle_deg + 10
            outer_span = (foreground.depth_cm / math.tan(math.radians(outer_right)) -
                          foreground.depth_cm / math.tan(math.radians(outer_left)))
            interval = (span, max(span, outer_span))
            if math.isfinite(candidate) and span <= candidate <= interval[1]:
                estimated_width = candidate
            else:
                codes.append("edge_model_inconsistent")
    if equal_ranges:
        codes.append("nearly_equal_slant_ranges")
    if coarse:
        # Five separated samples do not establish adjacent physical boundaries.
        span = interval = estimated_width = observed_span = None
        edges = []
        boundaries = []
        codes.append("coarse_only")
    width_available = span is not None
    if "servo_signal_fault" in codes:
        reason = "Servo signal registers do not match the requested output; projected width is unavailable."
        suggestion = "Inspect the reported GPIO/PWM status and GP12 connection before trusting scan angles. Register checks cannot verify physical movement."
    elif "scan_pwm_fault" in codes:
        reason = "A servo PWM fault occurred during this sweep; recovered registers do not validate earlier angle samples."
        suggestion = "Check GP12/PWM and physical motion, then acquire a new complete sweep. The previous projected width is unavailable."
    elif "hardware_disabled" in codes:
        reason = "Ultrasonic hardware is disabled."
        suggestion = "Ultrasonic acquisition is disabled on this robot; check its USB configuration."
    elif "scan_in_progress" in codes:
        reason = "Scan is in progress; no completed current width is available."
        suggestion = "Keep the robot still and wait for the scan to finish."
    elif "stale_profile" in codes:
        reason = "These returns are expired or communication is stale; the gray points are historical."
        suggestion = "With live telemetry, disarm and click Scan while stopped again, or enable Auto scan while stationary."
    elif "scan_required" in codes:
        reason = "A completed scan is required to estimate an acoustic span."
        suggestion = "Disarm, keep the robot still and click Scan while stopped."
    elif "invalid_profile_length" in codes:
        reason = "The profile does not contain all thirteen angle slots."
        suggestion = "Check the binary protocol/schema and rerun a stopped scan."
    elif "no_valid_returns" in codes:
        reason = "No usable echo returns were received."
        suggestion = "Check sensor wiring, power, the ECHO gate, target distance and target material."
    elif coarse:
        reason = "Five-point coarse sweep only; object width and side clearance are not established."
        suggestion = "Inspect the five returns. Use Scan while stopped for a separate detailed profile if needed."
    elif width_available:
        reason = ("Both transitions were observed, but an angled/noisy face does not support the flat-face width model."
                  if "edge_model_inconsistent" in codes else
                  "Both foreground/background transitions were observed.")
        suggestion = "Repeat with a flat box face square to the sensor and compare with a ruler; beam spread remains uncalibrated."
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
        # Keep the physical-motion clue visible even when freshness is also a
        # problem. A valid echo in every commanded slot is not shaft feedback.
        reason += " Nearly equal ranges form a projected arc, not a verified object outline."
        suggestion = ("Watch the sensor itself rotate through the sweep. A fixed sensor or curved/wide reflector can produce nearly equal slant ranges. "
                      + suggestion)
    confidence = "Limited: edge midpoints from 10-degree samples; acoustic beam error uncalibrated" if width_available else "Unresolved"
    return ProfileAnalysis(points, groups, foreground_index, invalid, usable, width_available,
                           span, tuple(edges), interval, tuple(codes), reason, suggestion,
                           confidence, equal_ranges, estimated_width, observed_span, tuple(boundaries))


def analyze_targeted_profile(data, *, current=True):
    """Stage 3: actual mixed-angle observations, anchored to the fine return.

    The firmware publishes a whole-centimetre midpoint estimate in the existing
    apparent-width field. PC geometry adds its angular sampling bracket and
    coordinates; neither is calibrated physical width or a free-space map.
    Missing echoes stay in the ordered observation list and block an edge.
    """
    base = analyze_profile(data.get("scan_distances_cm"),current=current,
        age_ms=data.get("profile_age_ms",65535),ready=bool(data.get("profile_ready")),
        scanning=data.get("scan_status") in (1,2),hardware_enabled=bool(data.get("ultrasonic_enabled",True)),
        servo_pwm_status=data.get("servo_pwm_status",0),scan_pwm_fault=bool(data.get("scan_pwm_fault")),coarse=True)
    fine = fine_points(data)
    start = data.get("fine_start_deg",0)
    if not start or not fine:
        return base
    coarse = {p.angle_deg:p for p in base.points}
    center = min(base.points,key=lambda p:(p.range_cm,abs(p.angle_deg-90))).angle_deg if base.points else start+10
    seed = min(fine,key=lambda p:(p.range_cm,abs(p.angle_deg-center)))
    observed = {a:coarse.get(a) for a in (30,60,90,120,150)}
    fine_by_angle = {p.angle_deg:p for p in fine}
    for i in range(5): observed[start+i*5] = fine_by_angle.get(start+i*5)
    angles = sorted(observed)
    ordered = [observed[a] for a in angles]
    seed_at = angles.index(seed.angle_deg)
    lo = hi = seed_at
    tolerance = depth_tolerance(seed.forward_cm)
    while lo and ordered[lo-1] and abs(ordered[lo-1].forward_cm-seed.forward_cm) <= tolerance: lo -= 1
    while hi+1<len(ordered) and ordered[hi+1] and abs(ordered[hi+1].forward_cm-seed.forward_cm) <= tolerance: hi += 1
    front = tuple(ordered[lo:hi+1])
    foreground = ReturnGroup(front,median(p.forward_cm for p in front),min(p.range_cm for p in front))
    groups = tuple([ReturnGroup((p,),p.forward_cm,p.range_cm) for p in ordered[:lo] if p] +
                   [foreground] + [ReturnGroup((p,),p.forward_cm,p.range_cm) for p in ordered[hi+1:] if p])
    foreground_index = groups.index(foreground)
    points = tuple(p for p in ordered if p)
    invalid = tuple(i for i,p in enumerate(ordered) if not p)
    gates = {"servo_signal_fault","scan_pwm_fault","hardware_disabled","scan_in_progress",
             "scan_required","stale_profile","invalid_profile_length"}
    codes = [code for code in base.reason_codes if code in gates]
    boundaries, edges = [], []
    for side, inner, exterior in (("right",front[0],lo-1),("left",front[-1],hi+1)):
        if not 0 <= exterior < len(ordered): codes.append("scan_limit_"+side)
        elif ordered[exterior] is None: codes.append("missing_neighbour_"+side)
        elif ordered[exterior].forward_cm-inner.forward_cm <= depth_tolerance(inner.forward_cm): codes.append("no_background_"+side)
        else:
            edge = BoundaryEvidence(side,inner,ordered[exterior],foreground.depth_cm)
            boundaries.append(edge)
            edges.append(edge.angle_interval)
    usable = base.current
    span = max(p.right_cm for p in front)-min(p.right_cm for p in front) if len(front)>1 else None
    enough_fine = sum(p.index>=13 for p in front)>=2
    if not enough_fine: codes.append("insufficient_fine_returns")
    if len(front)<2: codes.append("single_ray")
    estimate = interval = None
    if usable and enough_fine and len(boundaries)==2 and span is not None:
        xr,xl = (b.midpoint_right_cm for b in boundaries)
        candidate = xr-xl
        outer = (foreground.depth_cm/math.tan(math.radians(angles[lo-1])) -
                 foreground.depth_cm/math.tan(math.radians(angles[hi+1])))
        interval = (span,max(span,outer))
        if span <= candidate <= interval[1]: estimate=candidate
        else: codes.append("edge_model_inconsistent")
    equal = len(points)>=5 and max(p.range_cm for p in points)-min(p.range_cm for p in points)<=max(2,.04*median(p.range_cm for p in points)) and points[-1].angle_deg-points[0].angle_deg>=60
    if equal: codes.append("nearly_equal_slant_ranges")
    if not usable:
        reason,suggestion = base.reason,base.suggestion
    elif estimate is not None:
        reason="Stage 3: both foreground/background transitions bracket an uncalibrated flat-face width estimate."
        suggestion="Compare the estimate and angular sampling bracket against a ruler. Beam spread, mounting and shaft calibration are not included in that bracket."
    elif "insufficient_fine_returns" in codes:
        reason="Stage 3: fewer than two fine returns belong to the selected surface. Location is available; width is unresolved."
        suggestion="Repeat with a broad stationary target and inspect the fine echo validity."
    elif any(code.startswith("scan_limit_") for code in codes):
        reason="Stage 3: the selected surface reaches a scan limit; an outer edge is not observed."
        suggestion="Centre the target or move it farther away so background is visible beyond both sides."
    elif any(code.startswith("missing_neighbour_") for code in codes):
        reason="Stage 3: a missing echo beside the selected group cannot establish an object edge."
        suggestion="Use a reflecting background behind both edges and repeat. A timeout is not evidence of clear space."
    elif any(code.startswith("no_background_") for code in codes):
        sides=", ".join(code.removeprefix("no_background_") for code in codes if code.startswith("no_background_"))
        reason=f"Stage 3: no farther background was observed at the {sides} boundary; width is unresolved."
        suggestion="Separate the box from clutter and expose background on both sides. The current local window may not include both edges."
    else:
        reason="Stage 3: the sampled surface does not support a consistent flat-face width model."
        suggestion="Keep the target stationary and square to the robot, then repeat with visible background."
    if equal:
        suggestion += " Nearly equal returns over a wide commanded sweep do not prove physical rotation or a box outline."
    confidence=(f"Conditional flat-face estimate; edge brackets {edges}; beam error uncalibrated" if estimate is not None
                else "Nearest sampled surface only; width unresolved")
    return ProfileAnalysis(points,groups,foreground_index,invalid,usable,estimate is not None,
        span if estimate is not None else None,tuple(edges),interval,tuple(codes),reason,suggestion,
        confidence,equal,estimate,span if usable else None,tuple(boundaries))
