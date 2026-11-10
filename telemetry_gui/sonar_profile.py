"""Advisory geometry for the desktop sonar view, never a navigation decision.

The sensor reports slant range, not a Cartesian obstacle boundary. This module
groups adjacent returns by forward-depth continuity so a flat face is not split
merely because its edge rays travel farther. Width can use measured background
edges or tentative repeated no-return transitions, with an explicit confidence label.
Ultrasonic beam spread and 10-degree sampling still prevent a physical-width
accuracy claim. All floating-point arithmetic here runs on the PC only.
"""
from dataclasses import dataclass, replace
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
class SampleAngle:
    """A commanded no-return slot; it is not a measured point in space."""
    index: int
    angle_deg: int


@dataclass(frozen=True)
class BoundaryEvidence:
    """Observed depth transition, not a measured physical edge.

    Lateral positions project the two bounding angles onto the foreground's
    median depth. They only illustrate the same flat-face model as the width
    estimate; a wide acoustic beam can put the real edge outside this bracket.
    """
    side: str
    inner: ReturnPoint
    outer: ReturnPoint | SampleAngle
    depth_cm: float
    inferred: bool = False
    corrected_angle_interval: tuple | None = None
    corrected_lateral_interval: tuple | None = None
    corrected_midpoint: float | None = None
    second_no_return_deg: float | None = None

    @property
    def angle_interval(self):
        if self.corrected_angle_interval is not None:
            return self.corrected_angle_interval
        return tuple(sorted((self.inner.angle_deg, self.outer.angle_deg)))

    @property
    def lateral_interval_cm(self):
        if self.corrected_lateral_interval is not None:
            return self.corrected_lateral_interval
        return tuple(sorted(self.depth_cm / math.tan(math.radians(angle))
                            for angle in self.angle_interval))

    @property
    def midpoint_right_cm(self):
        if self.corrected_midpoint is not None:
            return self.corrected_midpoint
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
    calibration_label: str = ""
    sample_order: tuple = ()
    edge_candidates: tuple = ()

    @property
    def adjacent_segments(self):
        """Only observed, consecutive slots in a single depth-continuous group."""
        return tuple((first, second) for group in self.groups
                     for first, second in zip(group.points, group.points[1:])
                     if ((self.sample_order.index(second.index) == self.sample_order.index(first.index)+1)
                         if self.sample_order else second.index == first.index + 1))

    @property
    def foreground(self):
        return self.groups[self.foreground_index] if self.foreground_index is not None else None

    @property
    def inferred_edges(self):
        return tuple(edge.side for edge in self.boundaries if edge.inferred)


def depth_tolerance(depth_cm):
    """A display grouping heuristic, not an accuracy/clearance tolerance."""
    return max(6.0, .15 * depth_cm)


def _edge_across_gap(side, inner, outer, depth_cm):
    """Bracket an uncertain transition with two actual echoes across one miss."""
    if (outer is not None and abs(outer.angle_deg - inner.angle_deg) <= 20 and
            outer.forward_cm > inner.forward_cm + depth_tolerance(inner.forward_cm)):
        return BoundaryEvidence(side, inner, outer, depth_cm)
    return None


def search_toward_no_return(side, inner, ordered, angles, no_returns, start, depth_cm):
    """A search hint across missing samples, separate from width evidence."""
    step = -1 if side == "right" else 1
    for index in range(start, -1 if step < 0 else len(angles), step):
        if ordered[index] is not None:
            break
        if angles[index] in no_returns:
            return BoundaryEvidence(side, inner, SampleAngle(index, angles[index]), depth_cm, True)
    return None


def _point(index, value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if not math.isfinite(value) or not 1 <= value <= MAX_RANGE_CM:
        return None
    angle = ANGLES[index]
    radians = math.radians(angle)
    return ReturnPoint(index, angle, value, value * math.cos(radians), value * math.sin(radians))


def edge_follow_up(data):
    return bool(data.get("scan_targeted") and (
        data.get("scan_progress", 0) > 10 or
        (data.get("scan_status") == 2 and data.get("scan_phase") == 3)))


def coarse_scan(data):
    """Mission SCAN is state 5; only mission acquisition ends at progress 5.

    Stopped detailed diagnostics clear ready on start.
    These existing fields identify the sparse result without extra wire bits.
    """
    if data.get("feature_revision", 0) < 1:
        return False
    if data.get("scan_targeted"):
        return not edge_follow_up(data)
    return bool((data.get("profile_ready") and data.get("scan_progress") == 5) or
                (data.get("running") and data.get("nav_state") == 5 and not data.get("diagnostic_scan")
                 and not data.get("profile_ready") and data.get("scan_progress", 0) <= 5))


def scan_position_total(data):
    if data.get("scan_targeted"):
        return 16 if edge_follow_up(data) else 10
    return 5 if coarse_scan(data) else 13 if bench_edge_scan(data) else 18


def sweep_result(data):
    """Bench wheel-assisted sideways width sweep result, or None.

    The bench firmware marks a sweep result with scan_targeted and no fine
    window. apparent_width_cm is the robot's width; the clearance fields carry
    the raw edge offsets in millimetres from the starting centre line, encoded
    as offset + 201 so edges on the far side of the start line stay visible.
    """
    if not (data.get("manual_test_enabled") and data.get("scan_targeted")
            and not data.get("fine_start_deg") and data.get("profile_ready")):
        return None
    edges = data.get("scan_valid_rays", 0)
    return {"complete": data.get("scan_status") == 3 and bool(data.get("apparent_width_available")),
            "width_cm": data.get("apparent_width_cm", 0) if data.get("apparent_width_available") else None,
            # Wire: 0 = not found, else offset_mm + 201 (-200..199 mm, signed).
            "right_edge_mm": data.get("right_clearance_cm", 0) - 201 if data.get("right_clearance_cm") else None,
            "left_edge_mm": data.get("left_clearance_cm", 0) - 201 if data.get("left_clearance_cm") else None,
            "edges": edges, "start_cm": data.get("closest_distance_cm", 0),
            "status": data.get("scan_status"), "duration_s": data.get("scan_duration_ms", 0) / 1000}


def sweep_running(data):
    return bool(data.get("manual_test_enabled") and data.get("diagnostic_scan")
                and data.get("scan_status") in (1, 2))


def bench_edge_scan(data):
    return bool(data.get("feature_revision") == 3 and data.get("manual_test_enabled") and
                not data.get("scan_targeted") and not data.get("fine_start_deg") and
                (data.get("diagnostic_scan") or
                 (data.get("profile_ready") and data.get("scan_progress") == 13)))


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
    return (f"E{point.index-17}" if point.index >= 18 else f"F{point.index-12}" if point.index >= 13 else
            f"#{point.index//3+1 if coarse_scan(data) else point.index+1}")


def analyze_profile(distances, *, current=True, age_ms=0, ready=True, scanning=False,
                    hardware_enabled=True, servo_pwm_status=0, scan_pwm_fault=False, coarse=False,
                    no_return_mask=0):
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
    equal_ranges = nearly_equal_sweep(points)
    codes = []
    if (type(no_return_mask) is not int or not 0 <= no_return_mask < 1 << len(ANGLES) or
            any(no_return_mask & (1 << i) and value != 0 for i,value in enumerate(values))):
        codes.append("invalid_no_return_evidence")
        no_return_mask = 0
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
    candidates = []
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
                step = -1 if side == "right" else 1
                second = neighbour_index + step
                if (0 <= second < len(indexed) and no_return_mask & (1 << neighbour_index) and
                        no_return_mask & (1 << second)):
                    edge = BoundaryEvidence(side,endpoint,SampleAngle(neighbour_index,ANGLES[neighbour_index]),
                                            foreground.depth_cm,True,second_no_return_deg=ANGLES[second])
                    edges.append(edge.angle_interval)
                    boundaries.append(edge)
                    codes.append("inferred_no_return_"+side)
                    continue
                if 0 <= second < len(indexed) and len(foreground.points) >= 2:
                    candidate = _edge_across_gap(side, endpoint, indexed[second], foreground.depth_cm)
                    if candidate is not None:
                        candidates.append(candidate)
                codes.append("missing_neighbour_" + side)
                continue
            if neighbour.forward_cm <= endpoint.forward_cm + depth_tolerance(endpoint.forward_cm):
                codes.append("no_background_" + side)
                continue
            edges.append(tuple(sorted((endpoint.angle_deg, neighbour.angle_deg))))
            boundaries.append(BoundaryEvidence(side, endpoint, neighbour, foreground.depth_cm))
        bounded = len(edges) == 2 and len(foreground.points) >= 2
        # Similar slant ranges flag uncertain bearing, but do not erase two
        # independently bracketed transitions. A small finite target inside a
        # wide beam can produce a constant-range cluster. The result remains
        # an uncalibrated detection estimate; missing edges still suppress it.
        if usable and bounded:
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
        candidates = []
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
    elif "invalid_no_return_evidence" in codes:
        reason = "No-return evidence conflicts with the measured samples."
        suggestion = "Check matching firmware/dashboard revisions and acquire a new scan."
    elif "no_valid_returns" in codes:
        reason = "No usable echo returns were received."
        suggestion = "Check sensor wiring, power, the ECHO gate, target distance and target material."
    elif coarse:
        reason = "Five-point coarse sweep only; object width and side clearance are not established."
        suggestion = "Inspect the five returns. Use Scan while stopped for a separate detailed profile if needed."
    elif width_available:
        reason = ("Tentative edges inferred from repeated no-return samples; width has low confidence."
                  if any(edge.inferred for edge in boundaries) else
                  "Both transitions were observed, but an angled/noisy face does not support the flat-face width model."
                  if "edge_model_inconsistent" in codes else
                  "Both foreground/background transitions were observed.")
        suggestion = "Repeat with a flat box face square to the sensor and compare with a ruler; beam spread remains uncalibrated."
    elif "single_ray" in codes:
        reason = "The nearest return occupies only one angle; its span is unresolved."
        suggestion = "Use a larger target or move closer, then repeat a full sweep beyond both sides."
    elif any(code.startswith("missing_neighbour") for code in codes):
        reason = "A missing echo beside the nearest group cannot establish an object edge."
        suggestion = "Repeat a full stopped sweep. An inferred edge needs two adjacent angles with five clean no-return attempts each; isolated invalid echoes remain unknown."
    elif any(code.startswith("scan_limit") for code in codes):
        reason = "The nearest group reaches a scan limit; both object edges are not bracketed."
        suggestion = "Move the box farther away or centre it so the sweep extends beyond both sides."
    else:
        reason = "The adjacent returns do not establish farther background on both sides."
        suggestion = "Separate the box from background clutter and repeat the stopped scan."
    if equal_ranges:
        # Keep the physical-motion clue visible even when freshness is also a
        # problem. A valid echo in every commanded slot is not shaft feedback.
        reason += " Nearly equal ranges form a projected arc, not a verified object outline."
        suggestion = ("Watch the sensor itself rotate. A stationary head or a nearby background can produce similar ranges. "
                      "Compare an empty scene, a flat box at 50 cm and the same box moved to one side. "
                      + suggestion)
    confidence = ("Low confidence: edges inferred from repeated no returns; echo loss can mimic an edge; not clearance"
                  if width_available and any(edge.inferred for edge in boundaries) else
                  "Limited: edge midpoints from 10-degree samples; acoustic beam error uncalibrated" if width_available else "Unresolved")
    return ProfileAnalysis(points, groups, foreground_index, invalid, usable, width_available,
                           span, tuple(edges), interval, tuple(codes), reason, suggestion,
                           confidence, equal_ranges, estimated_width, observed_span, tuple(boundaries),
                           edge_candidates=tuple(candidates) if usable else ())


def _measured_grid_agrees_with_fine(grid, fine, start, no_returns):
    """Keep a same-sweep grid estimate only when finer evidence is compatible."""
    if not grid.current or grid.estimated_width_cm is None or len(grid.boundaries) != 2 or grid.inferred_edges:
        return False
    front = grid.foreground
    measured = {point.angle_deg: point for point in grid.points}
    right, left = grid.boundaries
    for i in range(5):
        angle = start + i * 5
        previous = measured.get(angle)
        inside = front.first.angle_deg <= angle <= front.last.angle_deg
        if no_returns & (1 << i):
            if previous or inside:
                return False
            continue
        point = fine.get(angle)
        if point is None:
            continue
        if previous or inside:
            reference = previous.forward_cm if previous else front.depth_cm
            if abs(point.forward_cm - reference) > depth_tolerance(min(point.forward_cm, reference)):
                return False
        elif angle <= right.outer.angle_deg or angle >= left.outer.angle_deg:
            endpoint = right.inner if angle <= right.outer.angle_deg else left.inner
            if point.forward_cm <= endpoint.forward_cm + depth_tolerance(endpoint.forward_cm):
                return False
        elif point.forward_cm < front.depth_cm - depth_tolerance(front.depth_cm):
            return False
    return True


def nearly_equal_sweep(points, minimum_span=0):
    """A diagnostic cue for similar ranges across a sweep or a bounded cluster."""
    distances = [point.range_cm for point in points]
    return (len(points) >= 5 and points[-1].angle_deg - points[0].angle_deg >= minimum_span and
            max(distances) - min(distances) <= max(4, .08 * median(distances)))


def analyze_targeted_profile(data, *, current=True, detailed=False):
    """Stage 3: actual mixed-angle observations, anchored to the fine return.

    The firmware publishes a whole-centimetre midpoint estimate in the existing
    apparent-width field. PC geometry adds its angular sampling bracket and
    coordinates; neither is calibrated physical width or a free-space map.
    Missing echoes stay in the ordered observation list and block an edge.
    """
    wide_grid = detailed or edge_follow_up(data)
    base = analyze_profile(data.get("scan_distances_cm"),current=current,
        age_ms=data.get("profile_age_ms",65535),ready=bool(data.get("profile_ready")),
        scanning=data.get("scan_status") in (1,2),hardware_enabled=bool(data.get("ultrasonic_enabled",True)),
        servo_pwm_status=data.get("servo_pwm_status",0),scan_pwm_fault=bool(data.get("scan_pwm_fault")),coarse=not wide_grid,
        no_return_mask=data.get("scan_no_return_mask",0) if data.get("feature_revision")==3 else 0)
    fine = fine_points(data)
    start = data.get("fine_start_deg",0)
    probes = data.get("edge_probes", {}) if detailed else {}
    if not (start and (fine or detailed)) and not probes:
        return base
    coarse = {p.angle_deg:p for p in base.points}
    coarse_points = [p for p in base.points if p.index % 3 == 0]
    center = min(coarse_points,key=lambda p:(p.range_cm,abs(p.angle_deg-90))).angle_deg if coarse_points else start+10
    seed = min(fine,key=lambda p:(p.range_cm,abs(p.angle_deg-center))) if not detailed else None
    observed = {a:coarse.get(a) for a in (ANGLES if wide_grid else (30,60,90,120,150))}
    no_returns = {30+i*10 for i in range(13) if (wide_grid or i%3==0) and data.get("feature_revision")==3 and
                  data.get("scan_no_return_mask",0) & (1 << i)}
    fine_by_angle = {p.angle_deg:p for p in fine}
    fine_mask = data.get("fine_no_return_mask",0) if data.get("feature_revision")==3 else 0
    fine_values = data.get("fine_distances_cm", ())
    fine_mask_ok = (isinstance(fine_values, (list, tuple)) and len(fine_values) == 5 and
                   all(type(v) is int and 0 <= v <= 400 for v in fine_values) and
                   type(fine_mask) is int and 0 <= fine_mask < 32 and
                   all(not fine_mask & (1 << i) or value == 0
                       for i,value in enumerate(fine_values)))
    for i in range(5 if start else 0):
        a = start+i*5
        observed[a] = fine_by_angle.get(a)
        no_returns.discard(a)
        if fine_mask_ok and fine_mask & (1 << i): no_returns.add(a)
    ambiguous_probes = False
    for angle, cm in probes.items():
        if not start and not cm:
            # An inconclusive new angle cannot erase a separately supported
            # wider transition. It still appears in the probe evidence list.
            ambiguous_probes = True
            continue
        radians = math.radians(angle)
        observed[angle] = (ReturnPoint(18+(angle-35)//10, angle, cm,
                                       cm*math.cos(radians), cm*math.sin(radians)) if 1 <= cm <= 400 else None)
        if cm == 401:
            no_returns.add(angle)
    angles = sorted(observed)
    ordered = [observed[a] for a in angles]
    if detailed:
        valid_points = [p for p in ordered if p]
        if not valid_points:
            return base
        seed = min((coarse.values() if not start and coarse else valid_points),
                   key=lambda p: (p.range_cm, abs(p.angle_deg-90)))
    seed_at = angles.index(seed.angle_deg)
    lo = hi = seed_at
    tolerance = depth_tolerance(seed.forward_cm)
    def continuous(candidate, neighbour):
        reference = neighbour.forward_cm if detailed else seed.forward_cm
        limit = depth_tolerance(min(candidate.forward_cm, reference)) if detailed else tolerance
        return abs(candidate.forward_cm-reference) <= limit
    while lo and ordered[lo-1] and continuous(ordered[lo-1], ordered[lo]): lo -= 1
    while hi+1<len(ordered) and ordered[hi+1] and continuous(ordered[hi+1], ordered[hi]): hi += 1
    front = tuple(ordered[lo:hi+1])
    foreground = ReturnGroup(front,median(p.forward_cm for p in front),min(p.range_cm for p in front))
    groups = tuple([ReturnGroup((p,),p.forward_cm,p.range_cm) for p in ordered[:lo] if p] +
                   [foreground] + [ReturnGroup((p,),p.forward_cm,p.range_cm) for p in ordered[hi+1:] if p])
    foreground_index = groups.index(foreground)
    points = tuple(p for p in ordered if p)
    invalid = tuple(i for i,p in enumerate(ordered) if not p)
    gates = {"servo_signal_fault","scan_pwm_fault","hardware_disabled","scan_in_progress",
             "scan_required","stale_profile","invalid_profile_length","invalid_no_return_evidence"}
    codes = [code for code in base.reason_codes if code in gates]
    if start and not fine_mask_ok: codes.append("invalid_no_return_evidence")
    boundaries, edges, candidates = [], [], []
    for side, inner, exterior in (("right",front[0],lo-1),("left",front[-1],hi+1)):
        limit = "scan_limit_" + side
        # An inward probe cannot establish an outer edge while the coarse
        # face still reaches that endpoint.
        if (probes and not start and limit in base.reason_codes) or not 0 <= exterior < len(ordered):
            codes.append(limit)
        elif ordered[exterior] is None:
            second = exterior + (-1 if side=="right" else 1)
            # A confirmed no-return midpoint can coexist with a farther
            # measured echo. Keep the measured bracket across that midpoint.
            if (not start and probes.get(angles[exterior]) == 401 and 0 <= second < len(angles)):
                measured = _edge_across_gap(side, inner, ordered[second], foreground.depth_cm)
                if measured is not None:
                    boundaries.append(measured)
                    edges.append(measured.angle_interval)
                    continue
            if (0 <= second < len(angles) and angles[exterior] in no_returns and
                    angles[second] in no_returns):
                edge = BoundaryEvidence(side,inner,SampleAngle(exterior,angles[exterior]),
                                        foreground.depth_cm,True,second_no_return_deg=angles[second])
                boundaries.append(edge)
                edges.append(edge.angle_interval)
                codes.append("inferred_no_return_"+side)
            else:
                if len(front) >= 2:
                    candidate = (_edge_across_gap(side, inner, ordered[second], foreground.depth_cm)
                                 if 0 <= second < len(ordered) else None)
                    if candidate is None and detailed:
                        candidate = search_toward_no_return(side, inner, ordered, angles, no_returns,
                                                            exterior, foreground.depth_cm)
                    if candidate is not None:
                        candidates.append(candidate)
                codes.append("missing_neighbour_"+side)
        elif ordered[exterior].forward_cm-inner.forward_cm <= depth_tolerance(inner.forward_cm): codes.append("no_background_"+side)
        else:
            edge = BoundaryEvidence(side,inner,ordered[exterior],foreground.depth_cm)
            boundaries.append(edge)
            edges.append(edge.angle_interval)
    usable = base.current and (not start or fine_mask_ok)
    span = max(p.right_cm for p in front)-min(p.right_cm for p in front) if len(front)>1 else None
    enough_fine = detailed or sum(p.index>=13 for p in front)>=2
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
    equal = nearly_equal_sweep(points, minimum_span=60)
    if equal: codes.append("nearly_equal_slant_ranges")
    # A later miss still blocks the mixed-angle estimate. For a stopped
    # diagnostic sweep the original full grid is an independent observation
    # of the same scene. Keep its wider brackets when both were measured and
    # the finer evidence does not contradict them.
    if (start and detailed and usable and estimate is None and
            any(code.startswith("missing_neighbour_") for code in codes) and
            any(not value and not fine_mask & (1 << i) for i, value in enumerate(fine_values)) and
            _measured_grid_agrees_with_fine(base, fine_by_angle, start, fine_mask)):
        return replace(base, reason_codes=base.reason_codes + ("coarse_grid_fallback",),
            reason="A fine echo was missed. Both displayed edges come from the original grid of this stopped scan.",
            suggestion="Repeat the stopped scan to try for narrower brackets. Compare the acoustic estimate with a measured target.",
            confidence="Original grid estimate with 10° edge brackets. Beam error remains uncalibrated.")
    if not usable:
        reason,suggestion = base.reason,base.suggestion
    elif estimate is not None:
        reason=("Stage 3: tentative edges inferred from repeated no returns; width has low confidence."
                if any(edge.inferred for edge in boundaries) else
                "Stage 3: both foreground/background transitions bracket an uncalibrated flat-face width estimate.")
        suggestion="Compare the estimate and angular sampling bracket against a ruler. Beam spread, mounting and shaft calibration are not included in that bracket."
    elif "insufficient_fine_returns" in codes:
        reason="Stage 3: fewer than two fine returns belong to the selected surface. Location is available; width is unresolved."
        suggestion="Repeat with a broad stationary target and inspect the fine echo validity."
    elif any(code.startswith("scan_limit_") for code in codes):
        reason="Stage 3: the selected surface reaches a scan limit; an outer edge is not observed."
        suggestion="Centre the target or move it farther away so the sweep extends beyond both sides."
    elif any(code.startswith("missing_neighbour_") for code in codes):
        reason="Stage 3: a missing echo beside the selected group cannot establish an object edge."
        suggestion="Use a full stopped sweep to observe beyond both edges. Two adjacent angles with five clean no-return attempts each can support a tentative edge; faults remain unknown."
    elif any(code.startswith("no_background_") for code in codes):
        sides=", ".join(code.removeprefix("no_background_") for code in codes if code.startswith("no_background_"))
        reason=f"Stage 3: no farther background was observed at the {sides} boundary; width is unresolved."
        suggestion=("Centre the target or move it farther from the sensor, with a reflecting background visible past both sides."
                    if wide_grid else
                    "Separate the box from clutter and request a full stopped sweep beyond both sides.")
    else:
        reason="Stage 3: the sampled surface does not support a consistent flat-face width model."
        suggestion="Keep the target stationary and square to the robot, then repeat a full stopped sweep."
    if equal:
        reason += " Nearly equal ranges across the commanded sweep. Check that the sensor head actually turns."
        suggestion = "Compare an empty scene, a flat box at 50 cm, and the same box moved to one side. " + suggestion
    if probes:
        reason += f" Added {len(probes)} stopped edge probes within 30°–150°."
    if ambiguous_probes and estimate is not None:
        reason += " Ambiguous probes were excluded; wider supported brackets are shown where needed."
    confidence=("Low confidence: repeated no-return edges; echo loss can mimic an edge; not clearance"
                if estimate is not None and any(edge.inferred for edge in boundaries) else
                f"Conditional flat-face estimate; edge brackets {edges}; beam error uncalibrated" if estimate is not None
                else "Nearest sampled surface only; width unresolved")
    return ProfileAnalysis(points,groups,foreground_index,invalid,usable,estimate is not None,
        span if estimate is not None else None,tuple(edges),interval,tuple(codes),reason,suggestion,
        confidence,equal,estimate,span if usable else None,tuple(boundaries),
        sample_order=tuple(p.index if p else -1-i for i,p in enumerate(ordered)) if detailed else (),
        edge_candidates=tuple(candidates) if usable or (detailed and (not start or fine_mask_ok) and
            set(base.reason_codes).intersection(gates) == {"stale_profile"}) else ())


def analyze_detailed_profile(data, *, current=True):
    """Merge the full 13-ray scan with its newer, separately sampled fine rays.

    Fine invalids supersede grid values in the mixed estimate. The original
    grid can supply a separate, wider estimate if both of its edges were
    measured and the fine evidence agrees.
    """
    return analyze_targeted_profile(data, current=current, detailed=True)
