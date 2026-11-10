"""Measured desktop scan geometry. No motor, serial, or navigation side effects.

Angles use 0=right, 90=forward, 180=left, measured about the servo pivot.
The range output is half the Tx -> reflector -> Rx path. Axis projections are
conditional points on a bistatic ellipse, not measured echo bearings. Beam
margins must be measured for this mounting/target family and range; a nominal
datasheet cone is deliberately not supplied as a default.
"""
from dataclasses import asdict, dataclass, replace
from itertools import product
import json
import math

from sonar_profile import (ANGLES, BoundaryEvidence, ProfileAnalysis, ReturnGroup,
                           ReturnPoint, SampleAngle, analyze_profile, coarse_scan,
                           depth_tolerance, search_toward_no_return)


def number(value, name, low, high):
    if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be between {low} and {high}")
    return float(value)


@dataclass(frozen=True)
class BeamSample:
    distance_cm: float
    right_deg: float
    left_deg: float
    uncertainty_deg: float

    def __post_init__(self):
        for key, low, high in (("distance_cm", 2, 400), ("right_deg", 0, 60),
                               ("left_deg", 0, 60), ("uncertainty_deg", .1, 30)):
            number(getattr(self, key), key, low, high)


@dataclass(frozen=True)
class ScanGeometry:
    actual_angles_deg: tuple  # physical angles at commanded 30, 90, 150
    spacing_mm: float
    pivot_forward_mm: float = 0
    pivot_right_mm: float = 0
    angle_uncertainty_deg: float = 2
    range_uncertainty_cm: float = 1
    beam_samples: tuple = ()
    version: int = 1

    def __post_init__(self):
        if type(self.version) is not int or self.version != 1 or len(self.actual_angles_deg) != 3:
            raise ValueError("Expected geometry version 1 and three measured angles")
        a, b, c = [number(x, "Measured angle", 1, 179) for x in self.actual_angles_deg]
        if not (a < b < c or a > b > c):
            raise ValueError("Measured angles must be strictly monotonic; check the head's direction")
        number(self.spacing_mm, "Tx/Rx centre spacing (mm)", 1, 100)
        number(self.pivot_forward_mm, "Pivot forward offset (mm)", -100, 100)
        number(self.pivot_right_mm, "Pivot right offset (mm)", -100, 100)
        number(self.angle_uncertainty_deg, "Angle uncertainty", .1, 15)
        number(self.range_uncertainty_cm, "Range uncertainty", .1, 20)
        if any(not isinstance(s, BeamSample) for s in self.beam_samples):
            raise ValueError("Invalid beam sample")
        distances = [s.distance_cm for s in self.beam_samples]
        if distances != sorted(set(distances)):
            raise ValueError("Beam reference distances must be unique and sorted")

    def angle(self, command):
        number(command, "Commanded angle", 30, 150)
        i = 0 if command <= 90 else 1
        start = 30 + 60 * i
        return self.actual_angles_deg[i] + (command - start) / 60 * (
            self.actual_angles_deg[i+1] - self.actual_angles_deg[i])

    def origin(self, angle):
        a = math.radians(angle)
        f, r = self.pivot_forward_mm / 10, self.pivot_right_mm / 10
        return f * math.cos(a) + r * math.sin(a), f * math.sin(a) - r * math.cos(a)

    def axis_point(self, index, command, reported_cm):
        a = self.angle(command)
        half_baseline = self.spacing_mm / 20
        if reported_cm <= half_baseline:
            return None
        # Exact for a reflector on the axis through the transducer midpoint.
        # Off-axis reflectors lie elsewhere on the same ellipse.
        radius = math.sqrt(reported_cm ** 2 - half_baseline ** 2)
        x, y = self.origin(a)
        t = math.radians(a)
        return ReturnPoint(index, a, reported_cm, x + radius * math.cos(t), y + radius * math.sin(t))

    def beam_at(self, distance):
        samples = self.beam_samples
        if not samples:
            return None
        # A single reference covers only the stated ruler tolerance. Multiple
        # references interpolate; never silently extrapolate a beam calibration.
        if distance < samples[0].distance_cm - self.range_uncertainty_cm or distance > samples[-1].distance_cm + self.range_uncertainty_cm:
            return None
        if len(samples) == 1 or distance <= samples[0].distance_cm:
            return samples[0]
        for a, b in zip(samples, samples[1:]):
            if distance <= b.distance_cm:
                w = (distance-a.distance_cm)/(b.distance_cm-a.distance_cm)
                return BeamSample(distance, a.right_deg+w*(b.right_deg-a.right_deg),
                                  a.left_deg+w*(b.left_deg-a.left_deg),
                                  max(a.uncertainty_deg, b.uncertainty_deg))
        return samples[-1]

    def dumps(self):
        return json.dumps(asdict(self), indent=2, allow_nan=False) + "\n"

    @classmethod
    def loads(cls, text):
        data = json.loads(text)
        data["actual_angles_deg"] = tuple(data["actual_angles_deg"])
        data["beam_samples"] = tuple(BeamSample(**v) for v in data.get("beam_samples", []))
        return cls(**data)


def _observations(data, geometry):
    values = data.get("scan_distances_cm", ())
    mask = data.get("scan_no_return_mask", 0) if data.get("feature_revision") == 3 else 0
    mask = mask if type(mask) is int and 0 <= mask < 8192 else 0
    observed = {}
    for i, command in enumerate(ANGLES):
        if coarse_scan(data) and i % 3:
            continue
        value = values[i] if i < len(values) else 0
        observed[command] = (i, value, bool(mask & (1 << i)))
    start, fine = data.get("fine_start_deg", 0), data.get("fine_distances_cm", ())
    fmask = data.get("fine_no_return_mask", 0) if data.get("feature_revision") == 3 else 0
    fmask = fmask if type(fmask) is int and 0 <= fmask < 32 else 0
    if type(start) is int and 30 <= start <= 130 and len(fine) == 5:
        for i, value in enumerate(fine):
            # Later fine measurements supersede coarse data, including misses.
            observed[start+i*5] = (13+i, value, bool(fmask & (1 << i)))
    for command, value in data.get("edge_probes", {}).items():
        if not start and not value:
            continue  # Use independent grid evidence when a midpoint is ambiguous.
        observed[command] = (18+(command-35)//10, 0 if value == 401 else value, value == 401)
    result = []
    for command in sorted(observed, key=geometry.angle):
        index, value, missing = observed[command]
        valid = type(value) in (int, float) and math.isfinite(value) and 1 <= value <= 400
        point = geometry.axis_point(index, command, value) if valid else None
        result.append((geometry.angle(command), index, point, missing and value == 0))
    return result


def analyze_geometry(data, geometry, *, current=True):
    """Flat-face advisory estimate with measured servo and effective beam model.

    No return is tentative edge evidence only after two adjacent clean slots.
    Unknown/fault samples and scan limits never become object boundaries.
    """
    base = analyze_profile(data.get("scan_distances_cm"), current=current,
        age_ms=data.get("profile_age_ms", 65535), ready=bool(data.get("profile_ready")),
        scanning=bool(data.get("diagnostic_scan") or data.get("scan_status") in (1, 2)),
        hardware_enabled=bool(data.get("ultrasonic_enabled", True)),
        servo_pwm_status=data.get("servo_pwm_status", 0), scan_pwm_fault=bool(data.get("scan_pwm_fault")),
        no_return_mask=data.get("scan_no_return_mask", 0) if data.get("feature_revision") == 3 else 0)
    ordered = _observations(data, geometry)
    points = tuple(row[2] for row in ordered if row[2])
    groups_list = []
    last_at = -2
    for i, (_, _, p, _) in enumerate(ordered):
        if p is None:
            continue
        if (i == last_at + 1 and groups_list and abs(p.forward_cm-groups_list[-1][-1].forward_cm)
                <= depth_tolerance(min(p.forward_cm, groups_list[-1][-1].forward_cm))):
            groups_list[-1].append(p)
        else:
            groups_list.append([p])
        last_at = i
    # For a perpendicular face, off-axis beam detections project in front of
    # the face. The deepest axis projection is the conditional face depth.
    groups = tuple(ReturnGroup(tuple(g), max(p.forward_cm for p in g), min(p.range_cm for p in g))
                   for g in groups_list)
    selected = min(range(len(groups)), key=lambda i: (groups[i].nearest_cm,
                   min(abs(p.angle_deg-90) for p in groups[i].points))) if groups else None
    if data.get("edge_probes") and not data.get("fine_start_deg"):
        anchor = min((p for p in points if p.index < len(ANGLES)),
                     key=lambda p: (p.range_cm, abs(p.index-6), p.index), default=None)
        if anchor is not None:
            selected = next(i for i, group in enumerate(groups) if anchor in group.points)
    front = groups[selected] if selected is not None else None
    codes = [code for code in base.reason_codes if code in {
        "servo_signal_fault", "scan_pwm_fault", "hardware_disabled", "scan_in_progress",
        "scan_required", "stale_profile", "invalid_profile_length", "invalid_no_return_evidence"}]
    fine = data.get("fine_distances_cm", ())
    fmask = data.get("fine_no_return_mask", 0) if data.get("feature_revision") == 3 else 0
    if type(fmask) is not int or not 0 <= fmask < 32 or any(fmask & (1 << i) and v != 0 for i, v in enumerate(fine)):
        codes.append("invalid_no_return_evidence")
    usable = not codes
    show_candidates = usable or set(codes) == {"stale_profile"}
    edges = []
    candidates = []
    if front:
        probe_only = bool(data.get("edge_probes") and not data.get("fine_start_deg"))
        reversed_head = geometry.angle(30) > geometry.angle(150)
        for side, endpoint, step in (("right", front.first, -1), ("left", front.last, 1)):
            at = next(i for i, row in enumerate(ordered) if row[2] is endpoint) + step
            command_side = ("left" if side == "right" else "right") if reversed_head else side
            if ((probe_only and "scan_limit_"+command_side in base.reason_codes) or
                not 0 <= at < len(ordered)):
                codes.append("scan_limit_"+side)
                continue
            angle, index, neighbor, missing = ordered[at]
            if neighbor:
                if neighbor.forward_cm-endpoint.forward_cm <= depth_tolerance(endpoint.forward_cm):
                    codes.append("no_background_"+side)
                    continue
                edges.append(BoundaryEvidence(side, endpoint, neighbor, front.depth_cm))
            elif missing and 0 <= at+step < len(ordered) and ordered[at+step][3]:
                edges.append(BoundaryEvidence(side, endpoint, SampleAngle(index, angle), front.depth_cm,
                                              True, second_no_return_deg=ordered[at+step][0]))
            elif (missing and index >= 18 and not data.get("fine_start_deg") and
                  0 <= at+step < len(ordered) and ordered[at+step][2] and
                  ordered[at+step][2].forward_cm > endpoint.forward_cm + depth_tolerance(endpoint.forward_cm)):
                edges.append(BoundaryEvidence(side, endpoint, ordered[at+step][2], front.depth_cm))
            else:
                codes.append("missing_neighbour_"+side)
                if len(front.points) >= 2:
                    candidate = search_toward_no_return(side, endpoint, [row[2] for row in ordered],
                        [row[0] for row in ordered], {row[0] for row in ordered if row[3]}, at, front.depth_cm)
                    if candidate is not None:
                        candidates.append(candidate)
    beam = geometry.beam_at(front.depth_cm) if front else None
    estimate = interval = None
    corrected = []
    enough_fine = not data.get("scan_targeted") or (front and sum(13 <= p.index < 18 for p in front.points) >= 2)
    if not enough_fine:
        codes.append("insufficient_fine_returns")
    if front and len(front.points) >= 2 and enough_fine and usable and len(edges) == 2 and beam:
        for edge in edges:
            margin = beam.right_deg if edge.side == "right" else -beam.left_deg
            theta = sum(edge.angle_interval)/2
            bearing = theta + margin
            x = _edge_x(geometry, theta, bearing, front.depth_cm)
            values = []
            for head, beta, depth in product(
                    (edge.angle_interval[0]-geometry.angle_uncertainty_deg,
                     edge.angle_interval[1]+geometry.angle_uncertainty_deg),
                    (margin-beam.uncertainty_deg, margin+beam.uncertainty_deg),
                    (front.depth_cm-geometry.range_uncertainty_cm, front.depth_cm+geometry.range_uncertainty_cm)):
                values.append(_edge_x(geometry, head, head+beta, depth))
            if not all(math.isfinite(v) for v in values) or not math.isfinite(x):
                corrected = []
                break
            corrected.append(replace(edge, corrected_angle_interval=(min(edge.angle_interval)+margin,
                max(edge.angle_interval)+margin), corrected_lateral_interval=(min(values), max(values)),
                corrected_midpoint=x))
        candidate = corrected[0].midpoint_right_cm - corrected[1].midpoint_right_cm if len(corrected) == 2 else math.nan
        low = max(0, corrected[0].lateral_interval_cm[0]-corrected[1].lateral_interval_cm[1]) if len(corrected) == 2 else math.nan
        high = corrected[0].lateral_interval_cm[1]-corrected[1].lateral_interval_cm[0] if len(corrected) == 2 else math.nan
        if (all(math.isfinite(v) for v in (candidate, low, high)) and 0 < candidate <= high <= 800 and
                sum(corrected[0].angle_interval) < sum(corrected[1].angle_interval)):
            estimate, interval = candidate, (low, high)
        else:
            codes.append("edge_model_inconsistent")
    elif not front:
        codes.append("no_valid_returns")
    elif len(front.points) < 2:
        codes.append("single_ray")
    elif not beam:
        codes.append("beam_calibration_required")
    if not usable:
        reason, suggestion = base.reason, base.suggestion
    elif estimate is not None:
        reason = "Measured servo/beam model gives a conditional flat-face width estimate."
        suggestion = "Validate on another box and range. Beam response varies with target material and orientation; this is not navigation clearance."
    elif any(code.startswith("scan_limit_") for code in codes):
        reason = "The physical sweep does not bracket both edges."
        suggestion = "Measure the actual head travel. Centre the box within that travel and scan past both sides."
    elif any(code.startswith("missing_neighbour_") for code in codes):
        reason = "Unknown echoes still prevent an edge estimate."
        suggestion = "Repeat a stopped sweep; two adjacent clean no-return slots can support a tentative edge."
    elif "beam_calibration_required" in codes:
        reason = "Servo geometry applied; effective beam calibration is missing at this range."
        suggestion = "Capture a reference box with both edges visible, then fit its beam margins."
    else:
        reason = "The measured geometry does not support a bounded flat-face width."
        suggestion = "Inspect the head angles and target face; acquire a sweep beyond both edges."
    span = max(p.right_cm for p in front.points)-min(p.right_cm for p in front.points) if front and len(front.points)>1 and usable else None
    return ProfileAnalysis(points, groups, selected, tuple(row[1] for row in ordered if not row[2]),
        usable, estimate is not None, span if estimate is not None else None,
        tuple(e.angle_interval for e in (corrected or edges)), interval, tuple(codes), reason, suggestion,
        "Conditional measured model; parameter/sampling bounds, not a statistical accuracy guarantee" if estimate is not None else "Unresolved",
        base.nearly_equal_ranges, estimate, span, tuple(corrected or edges),
        calibration_label="conditional measured model · low confidence" if any(e.inferred for e in edges) else "measured model · conditional",
        sample_order=tuple(row[1] for row in ordered),
        edge_candidates=tuple(candidates) if show_candidates else ())


def _edge_x(geometry, head, bearing, depth):
    if not 1 <= bearing <= 179:
        return math.nan
    x, y = geometry.origin(head)
    return x + (depth-y)/math.tan(math.radians(bearing)) if depth > y else math.nan


def fit_beam(data, geometry, width_cm, distance_cm, *, current=True):
    """Fit to a centred, square reference face; this is calibration, not validation.

    distance_cm is from servo pivot to face. Each fit replaces the reference at
    that distance. Geometry edits must discard previous beam fits.
    """
    number(width_cm, "Reference width", 1, 200)
    number(distance_cm, "Pivot-to-face distance", 2, 400)
    result = analyze_geometry(data, geometry, current=current)
    if (not result.current or len(result.boundaries) != 2 or not result.foreground or len(result.foreground.points) < 2 or
            "insufficient_fine_returns" in result.reason_codes):
        raise ValueError("Reference rejected: a current complete scan must bracket both edges")
    if abs(result.foreground.depth_cm-distance_cm) > max(2*geometry.range_uncertainty_cm, .1*distance_cm):
        raise ValueError("Reference range disagrees with the echoes; check pivot-to-face distance and selected target")
    margins, uncertainties = [], []
    for edge in result.boundaries:
        theta = sum(sorted((edge.inner.angle_deg, edge.outer.angle_deg)))/2
        x, y = geometry.origin(theta)
        edge_x = width_cm/2 if edge.side == "right" else -width_cm/2
        actual = math.degrees(math.atan2(distance_cm-y, edge_x-x))
        margin = actual-theta if edge.side == "right" else theta-actual
        if not 0 <= margin <= 60:
            raise ValueError("Reference geometry is inconsistent: check physical angles, centring, width and pivot-to-face distance")
        margins.append(margin)
        uncertainties.append(abs(edge.inner.angle_deg-edge.outer.angle_deg)/2 + geometry.angle_uncertainty_deg +
                             math.degrees(math.atan2(geometry.range_uncertainty_cm, distance_cm)))
    sample = BeamSample(distance_cm, *margins, max(uncertainties))
    samples = sorted([s for s in geometry.beam_samples if s.distance_cm != distance_cm] + [sample], key=lambda s:s.distance_cm)
    return replace(geometry, beam_samples=tuple(samples))
